// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts nurbs/n_sided.rs.

namespace TedToolkit.Geometry;

/// <summary>Certified positional bounds for a fan of spline patches.</summary>
/// <param name="BoundaryDeviationBound">The maximum certified distance to the prescribed boundary halves.</param>
/// <param name="SeamGapBound">The maximum certified gap between adjacent patches along their common radial sides.</param>
public readonly record struct NSidedPatchCertificate(double BoundaryDeviationBound, double SeamGapBound);

/// <summary>Reports a patch fan whose boundary or radial seam exceeds the requested positional tolerance.</summary>
public sealed class NSidedPatchToleranceException : InvalidOperationException
{
    internal NSidedPatchToleranceException(NSidedPatchCertificate certificate, double tolerance)
        : base("The patch fan's boundary or radial seam could not be certified within the requested tolerance.")
    {
        Certificate = certificate;
        Tolerance = tolerance;
    }

    /// <summary>Gets the computed upper bounds.</summary>
    public NSidedPatchCertificate Certificate { get; }

    /// <summary>Gets the requested positional tolerance.</summary>
    public double Tolerance { get; }
}

public sealed partial class BSplineSurface
{
    internal const int MaximumCertifiedPatchSides = 64;
    private const int MaximumCertifiedPatchDegree = 17;

    /// <summary>Fills a loop with spline patches and certifies the positions of their boundary and radial seams.</summary>
    /// <param name="boundaries">Three to 64 polynomial splines oriented head to tail. Equal weights are allowed.</param>
    /// <param name="tolerance">The finite positive model-space limit for the boundary and seam gaps.</param>
    /// <param name="cancellationToken">Cancels preparation and certification.</param>
    /// <returns>The patches in boundary order, their common center data, and the two positional bounds.</returns>
    /// <remarks>The fill targets tangency along radial seams. The certificate bounds position only.</remarks>
    /// <exception cref="ArgumentException">The loop is invalid or a spline degree exceeds the certificate's supported range.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid.</exception>
    /// <exception cref="NotSupportedException">A boundary has unequal weights.</exception>
    /// <exception cref="NSidedPatchToleranceException">A positional bound exceeds the requested tolerance.</exception>
    /// <exception cref="ArithmeticException">The fill or its bounds cannot be represented.</exception>
    /// <exception cref="OperationCanceledException">The operation was canceled.</exception>
    public static (BSplineSurface[] Patches, NSidedPatchCenter Center, NSidedPatchCertificate Certificate) CreateCertifiedNSidedPatch(
        ReadOnlySpan<BSplineCurve> boundaries, double tolerance = Brep.DefaultTolerance, CancellationToken cancellationToken = default)
    {
        if (boundaries.Length is < 3 or > MaximumCertifiedPatchSides)
            throw new ArgumentException("A certified patch fan requires three to 64 sides.", nameof(boundaries));
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        var edges = new BSplineCurve[boundaries.Length];
        for (var i = 0; i < edges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var curve = boundaries[i] ?? throw new ArgumentException("Every boundary curve must be non-null.", nameof(boundaries));
            if (curve.Degree > MaximumCertifiedPatchDegree)
                throw new ArgumentException("The boundary degree exceeds the spline certificate's limit.", nameof(boundaries));
            if (!curve.Weights.IsEmpty && curve.Weights.IndexOfAnyExcept(curve.Weights[0]) >= 0)
                throw new NotSupportedException("A certified patch fan requires polynomial boundary curves.");
            edges[i] = curve.Weights.IsEmpty ? curve : BSplineCurve.CreateUnclamped(curve.Degree, curve.ControlPoints, curve.Knots);
        }

        var (patches, center) = BuildNSidedPatch(edges, Math.PI / 180, default, null, LoftModelTolerance, limitRadialFields: true);
        var certificate = CertifyPatchFan(edges, patches, cancellationToken);
        if (certificate.BoundaryDeviationBound > tolerance || certificate.SeamGapBound > tolerance)
            throw new NSidedPatchToleranceException(certificate, tolerance);
        return (patches, center, certificate);
    }

    internal static NSidedPatchCertificate CertifyPatchFan(BSplineCurve[] edges, BSplineSurface[] patches, CancellationToken token)
    {
        var origin = edges[0].ControlPoints[0];
        var localPatches = new BSplineSurface[patches.Length];
        var size = 0d;
        var degree = 0;
        var cropped = false;
        for (var i = 0; i < edges.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            var edge = edges[i];
            var patch = patches[i];
            degree = Math.Max(degree, Math.Max(edge.Degree, Math.Max(patch.DegreeU, patch.DegreeV)));
            var localEdge = BSplineCurve.CreateUnclamped(edge.Degree, LocalControls(edge.ControlPoints), edge.Knots);
            cropped |= !localEdge.IsClamped;
            edges[i] = localEdge.Extract(new(edge.DomainStart, edge.DomainEnd));
            localPatches[i] = new(patch.DegreeU, patch.DegreeV, LocalControls(patch.ControlPoints), patch.KnotsU, patch.KnotsV);
        }

        var boundaryGap = 0d;
        var seamGap = 0d;
        var unit = new ParameterInterval(0, 1);
        for (var i = 0; i < localPatches.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            var patch = localPatches[i];
            var next = localPatches[(i + 1) % localPatches.Length];
            var (first, second) = edges[i].Split(PatchFanMiddle(edges[i]));
            var bottom = patch.CreateIsoCurveAtV(patch.DomainV.Start);
            var left = next.CreateIsoCurveAtU(next.DomainU.Start);
            var right = patch.CreateIsoCurveAtU(patch.DomainU.End);
            var top = next.CreateIsoCurveAtV(next.DomainV.End);
            boundaryGap = Math.Max(boundaryGap, Compare(first, bottom));
            boundaryGap = Math.Max(boundaryGap, Compare(second.Reverse(), left));
            seamGap = Math.Max(seamGap, Compare(right, top));
        }

        // Budget rounding for translating, splitting, and extracting both operands in the loop's local coordinates.
        var operations = 12 * (degree + 1);
        var extractionFactor = cropped ? 12 : 8;
        var rounding = (extractionFactor * CertifiedGeometry.Gamma(operations) + 4 * CertifiedGeometry.Gamma(1)) * size
            + ((double)extractionFactor * operations + 4) * double.Epsilon;
        return new(IncludeRoundoff(boundaryGap), IncludeRoundoff(seamGap));

        double Compare(BSplineCurve first, BSplineCurve second) =>
            first.Reparameterize(unit).GetCertifiedDeviationBound(second.Reparameterize(unit));

        double IncludeRoundoff(double gap)
        {
            var bound = Math.BitIncrement((gap + rounding) * (1 + CertifiedGeometry.Gamma(3)));
            return double.IsFinite(bound) ? bound : throw new ArithmeticException("The patch gap exceeds the finite coordinate range.");
        }

        Point3d[] LocalControls(ReadOnlySpan<Point3d> controls)
        {
            var result = new Point3d[controls.Length];
            for (var i = 0; i < result.Length; i++)
            {
                var point = controls[i].OffsetFrom(origin).AsPoint();
                if (!point.IsFinite)
                    throw new ArithmeticException("The local patch controls exceed the finite coordinate range.");
                size = Math.Max(size, point.MaximumMagnitude);
                result[i] = point;
            }
            return result;
        }
    }
}
