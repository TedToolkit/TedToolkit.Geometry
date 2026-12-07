// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts surface::{boundary,n_sided,ruled} in solidcore-ops.

namespace TedToolkit.Geometry;

/// <summary>Reports an ordered boundary whose consecutive endpoints cannot be joined within tolerance.</summary>
public sealed class BrepBoundaryGapException : ArgumentException
{
    internal BrepBoundaryGapException(int joinIndex, double gap)
        : base("The boundary curves do not form a closed loop within tolerance.", "curves")
    {
        JoinIndex = joinIndex;
        Gap = gap;
    }

    /// <summary>Gets the index of the curve immediately before the failed join, counting from zero.</summary>
    public int JoinIndex { get; }

    /// <summary>Gets the measured distance between the adjoining endpoints.</summary>
    public double Gap { get; }
}

public static partial class BrepPrimitives
{
    /// <summary>Creates a sheet bounded by an ordered loop of spatial curves.</summary>
    /// <param name="curves">Three to 64 bounded curves in loop order. Individual directions may be reversed.</param>
    /// <param name="modelTolerance">The finite positive distance for endpoint joins and certification.</param>
    /// <param name="cancellationToken">Cancels construction.</param>
    /// <returns>A Coons face for three or four curves, or a certified stitched patch fan for five or more.</returns>
    /// <remarks>Three curves produce a triangular face with a singular side in its chart. Larger loops require
    /// polynomial boundaries and certify positional continuity on the fan's radial seams.</remarks>
    /// <exception cref="BrepBoundaryGapException">Consecutive curves cannot be joined within tolerance.</exception>
    /// <inheritdoc cref="BSplineSurface.CreateCertifiedNSidedPatch" path="/exception"/>
    public static Brep CreateBoundarySheet(ReadOnlySpan<ICurve3d> curves, double modelTolerance = Brep.DefaultTolerance,
        CancellationToken cancellationToken = default)
    {
        var sides = ReadBoundarySheetLoop(curves, modelTolerance, cancellationToken);
        if (sides.Length > 4)
            return BuildCertifiedPatchFan(sides, modelTolerance, cancellationToken).Sheet;
        var corner = sides[0].ControlPoints[0];
        var last = sides.Length == 4 ? sides[3].Reverse() : ProfileLine(corner, corner);
        var surface = BSplineSurface.CreateCoonsPatch(sides[0], sides[2].Reverse(), last, sides[1], modelTolerance, knotTolerance: 0);
        cancellationToken.ThrowIfCancellationRequested();
        return BuildNaturalSurfaceSheet(surface, [surface], modelTolerance, cancellationToken);
    }

    /// <summary>Creates a certified stitched sheet for an ordered loop of polynomial spline boundaries.</summary>
    /// <param name="curves">Three to 64 bounded curves in loop order, with either direction on each curve.</param>
    /// <param name="modelTolerance">The finite positive distance for endpoint joins and positional certification.</param>
    /// <param name="cancellationToken">Cancels construction and certification.</param>
    /// <returns>The stitched fan and its boundary and radial seam bounds.</returns>
    /// <exception cref="BrepBoundaryGapException">Consecutive curves cannot be joined within tolerance.</exception>
    /// <inheritdoc cref="BSplineSurface.CreateCertifiedNSidedPatch" path="/exception"/>
    public static (Brep Sheet, NSidedPatchCertificate Certificate) CreateNSidedSheet(ReadOnlySpan<ICurve3d> curves,
        double modelTolerance = Brep.DefaultTolerance, CancellationToken cancellationToken = default) =>
        BuildCertifiedPatchFan(ReadBoundarySheetLoop(curves, modelTolerance, cancellationToken), modelTolerance, cancellationToken);

    /// <summary>Builds a supported corner fan as a sheet with shared radial edges.</summary>
    /// <param name="sides">The five or more spatial boundaries and their adjacent surface traces in loop order.</param>
    /// <param name="modelTolerance">The positive model-space tolerance for preparation and certification.</param>
    /// <param name="tangencyToleranceRadians">The finite nonnegative tangent-field fitting tolerance.</param>
    /// <param name="cancellationToken">Cancels construction and radial seam certification.</param>
    /// <returns>The sheet and its positional bounds against the prepared spline boundaries and along the radial seams.</returns>
    /// <remarks>A boundary marked with <see cref="CoonsCornerSide.PreserveBoundaryCurve"/> uses its original halves
    /// as edges once they have been checked against their patch boundaries.</remarks>
    /// <exception cref="ArithmeticException">An original boundary half cannot be matched to the patch.</exception>
    /// <exception cref="NSidedPatchToleranceException">The prepared boundaries or radial seams exceed the tolerance.</exception>
    /// <inheritdoc cref="BSplineSurface.CreateNSidedCornerPatches" path="/exception"/>
    public static (Brep Sheet, NSidedPatchCertificate Certificate) CreateNSidedCornerSheet(ReadOnlySpan<CoonsCornerSide> sides,
        double modelTolerance = 1e-6, double tangencyToleranceRadians = BSplineSurface.CoonsCornerResolution,
        CancellationToken cancellationToken = default)
    {
        var (patches, center, prepared) = BSplineSurface.BuildSupportedCornerFan(sides, modelTolerance,
            tangencyToleranceRadians, cancellationToken);
        var certificate = BSplineSurface.CertifyPatchFan(prepared, patches, cancellationToken);
        if (certificate.BoundaryDeviationBound > modelTolerance || certificate.SeamGapBound > modelTolerance)
            throw new NSidedPatchToleranceException(certificate, modelTolerance);
        BSplineCurve?[]? originals = null;
        for (var i = 0; i < sides.Length; i++)
            if (sides[i].PreserveBoundaryCurve)
                (originals ??= new BSplineCurve?[sides.Length])[i] = sides[i].Boundary;
        return (BuildPatchFanSheet(patches, center, modelTolerance, cancellationToken, originals), certificate);
    }

    /// <summary>Creates one ruled face between two bounded profiles with exact knot compatibility.</summary>
    /// <param name="first">The curve at the minimum V.</param>
    /// <param name="last">The curve at the maximum V.</param>
    /// <param name="reverseLast">Whether to reverse the traversal of the last curve.</param>
    /// <param name="modelTolerance">The finite positive distance for detecting collapsed boundary geometry.</param>
    /// <param name="cancellationToken">Cancels construction.</param>
    /// <returns>A sheet with the two profiles as opposite boundaries.</returns>
    /// <exception cref="ArgumentException">A curve cannot be represented as an exact bounded spline.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">The compatible geometry cannot be represented.</exception>
    /// <exception cref="OperationCanceledException">The operation was canceled.</exception>
    public static Brep CreateRuledSheet(ICurve3d first, ICurve3d last, bool reverseLast = false,
        double modelTolerance = Brep.DefaultTolerance, CancellationToken cancellationToken = default)
    {
        ValidateBoundarySheetTolerance(modelTolerance);
        cancellationToken.ThrowIfCancellationRequested();
        var a = ReadBoundedSheetSpline(first, modelTolerance, nameof(first));
        var b = ReadBoundedSheetSpline(last, modelTolerance, nameof(last));
        var aligned = BSplineCurve.MakeCompatible([a, reverseLast ? b.Reverse() : b], knotTolerance: 0);
        var surface = BSplineSurface.CreateRuledBand(aligned[0], aligned[1]).SwapUV();
        return BuildNaturalSurfaceSheet(surface, [surface], modelTolerance, cancellationToken);
    }

    private static BSplineCurve[] ReadBoundarySheetLoop(ReadOnlySpan<ICurve3d> curves, double tolerance, CancellationToken token)
    {
        ValidateBoundarySheetTolerance(tolerance);
        if (curves.Length is < 3 or > BSplineSurface.MaximumCertifiedPatchSides)
            throw new ArgumentException("A boundary sheet requires three to 64 curves.", nameof(curves));
        var sides = new BSplineCurve[curves.Length];
        for (var i = 0; i < sides.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            sides[i] = ReadBoundedSheetSpline(curves[i], tolerance, nameof(curves));
        }

        var start = sides[0].Evaluate(sides[0].DomainStart);
        var end = sides[0].Evaluate(sides[0].DomainEnd, SplineKnotSide.Left);
        if (FindSheetJoin(end, sides[1], tolerance, out var endGap) is null)
        {
            if (FindSheetJoin(start, sides[1], tolerance, out var startGap) is null)
                throw new BrepBoundaryGapException(0, Math.Min(startGap, endGap));
            sides[0] = sides[0].Reverse();
            (start, end) = (end, start);
        }
        for (var i = 1; i < sides.Length; i++)
        {
            var curve = sides[i];
            var reverse = FindSheetJoin(end, curve, tolerance, out var gap) ?? throw new BrepBoundaryGapException(i - 1, gap);
            if (reverse)
                sides[i] = curve = curve.Reverse();
            end = curve.Evaluate(curve.DomainEnd, SplineKnotSide.Left);
        }
        var closing = ReadSheetGap(end, start);
        if (closing.Value > tolerance - closing.ErrorBound)
            throw new BrepBoundaryGapException(sides.Length - 1, closing.Value);
        return sides;
    }

    private static BSplineCurve ReadBoundedSheetSpline(ICurve3d curve, double tolerance, string name)
    {
        if (curve is Circle3d or Ellipse3d)
            throw new ArgumentException("Supply a bounded section with specified endpoints.", name);
        return ReadSweepSpline(curve, tolerance, name);
    }

    private static bool? FindSheetJoin(Point3d anchor, BSplineCurve curve, double tolerance, out double gap)
    {
        var start = ReadSheetGap(anchor, curve.Evaluate(curve.DomainStart));
        var end = ReadSheetGap(anchor, curve.Evaluate(curve.DomainEnd, SplineKnotSide.Left));
        gap = Math.Min(start.Value, end.Value);
        if (start.Value <= tolerance - start.ErrorBound)
            return false;
        return end.Value <= tolerance - end.ErrorBound ? true : null;
    }

    private static DistanceWithError ReadSheetGap(Point3d first, Point3d last) =>
        first.TryGetDistance(last, out var gap) ? gap : throw new ArithmeticException("The boundary distance exceeds double precision.");

    private static void ValidateBoundarySheetTolerance(double modelTolerance)
    {
        if (!(modelTolerance > 0 && double.IsFinite(modelTolerance)))
            throw new ArgumentOutOfRangeException(nameof(modelTolerance));
    }

    private static (Brep Sheet, NSidedPatchCertificate Certificate) BuildCertifiedPatchFan(BSplineCurve[] sides,
        double tolerance, CancellationToken token)
    {
        var (patches, center, certificate) = BSplineSurface.CreateCertifiedNSidedPatch(sides, tolerance, token);
        return (BuildPatchFanSheet(patches, center, tolerance, token), certificate);
    }

    private static Brep BuildPatchFanSheet(BSplineSurface[] patches, NSidedPatchCenter center, double tolerance,
        CancellationToken token, ReadOnlySpan<BSplineCurve?> originals = default)
    {
        var boundary = new SolidBoundary(tolerance);
        var centre = boundary.AddVertex(center.Point);
        var corners = new BrepVertexId[patches.Length];
        var middles = new BrepVertexId[patches.Length];
        var radial = new BrepEdgeId[patches.Length];
        for (var i = 0; i < patches.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            var patch = patches[i];
            var (u0, u1) = patch.DomainU;
            var v0 = patch.DomainV.Start;
            corners[i] = boundary.AddVertex(patch.Evaluate(u0, v0));
            middles[i] = boundary.AddVertex(patch.Evaluate(u1, v0));
            radial[i] = boundary.AddSplineEdge(patch.CreateIsoCurveAtU(u1), middles[i], centre);
        }
        for (var i = 0; i < patches.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            var patch = patches[i];
            var previous = (i + patches.Length - 1) % patches.Length;
            var (u0, u1) = patch.DomainU;
            var (v0, v1) = patch.DomainV;
            var bottomCurve = patch.CreateIsoCurveAtV(v0);
            var leftCurve = patch.CreateIsoCurveAtU(u0);
            if (!originals.IsEmpty && originals[i] is { } current)
                bottomCurve = RetainFanCurveHalf(current, bottomCurve, firstHalf: true, tolerance);
            if (!originals.IsEmpty && originals[previous] is { } prior)
                leftCurve = RetainFanCurveHalf(prior, leftCurve, firstHalf: false, tolerance);
            var bottom = boundary.AddSplineEdge(bottomCurve, corners[i], middles[i]);
            var left = boundary.AddSplineEdge(leftCurve, corners[i], middles[previous]);
            Point3d a = new(u0, v0, 0), b = new(u1, v0, 0), c = new(u1, v1, 0), d = new(u0, v1, 0);
            boundary.AddTrimmedFace(patch,
                [Trim(bottom, a, b), Trim(radial[i], b, c), Trim(radial[previous], d, c, true), Trim(left, a, d, true)]);
        }
        return boundary.Build(closed: false);

        BrepTrim Trim(BrepEdgeId edge, Point3d first, Point3d last, bool reversed = false) =>
            new(edge, null, reversed, new LineSegment3d(first, last).ToBSplineCurve().Reparameterize(boundary.GetEdge(edge).Interval));
    }

    private static BSplineCurve RetainFanCurveHalf(BSplineCurve original, BSplineCurve iso, bool firstHalf, double tolerance)
    {
        // The patch index gives the original side uniquely. The second half is
        // stored from the next corner back to the midpoint, like the left isocurve.
        var midpoint = double.Lerp(original.DomainStart, original.DomainEnd, .5);
        var half = firstHalf ? original.Extract(new(original.DomainStart, midpoint))
            : original.Extract(new(midpoint, original.DomainEnd)).Reverse();
        if (!half.FitsAlignedCurve(iso, tolerance))
            throw new ArithmeticException("The original boundary half does not follow its patch side within tolerance.");
        return half;
    }
}
