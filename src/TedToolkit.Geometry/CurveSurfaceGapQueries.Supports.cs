// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the full-interval support test in SolidCore's offset/curve_on_surfaces.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;
using Vector = TedToolkit.Geometry.PlanarBlendSpine.EnclosedVector;

namespace TedToolkit.Geometry;

public static partial class CurveGapQueries
{
    /// <summary>Certifies that a spatial curve stays within a model-space tolerance of each of two supporting surfaces.</summary>
    /// <param name="curve">A spatial line, conic, or B-spline.</param>
    /// <param name="first">The first support.</param>
    /// <param name="second">The second support.</param>
    /// <param name="tolerance">A finite positive distance.</param>
    /// <param name="interval">The finite positive-length curve interval to check, or its natural interval.</param>
    /// <param name="firstDomain">An optional parameter rectangle on the first support.</param>
    /// <param name="secondDomain">An optional parameter rectangle on the second support.</param>
    /// <param name="cancellationToken">Cancels subdivision.</param>
    /// <returns>True when the entire interval is certified on both supports. False also covers an inconclusive search.</returns>
    /// <remarks>Supports planes, cylinders and cones, B-spline surfaces, and constant normal offsets of B-spline
    /// surfaces. With no rectangle, analytic surfaces use their natural unbounded extent and splines use their
    /// active rectangle. Radial rectangles measure U in radians. A cone rectangle narrower than a half turn
    /// admits a segment or a clamped two-point linear B-spline when one positive-radius ruling strictly inside U
    /// certifies the curve and its endpoint heights can be enclosed within V. Partial cone and cylinder
    /// charts can also certify a single clamped Bézier span with positive weights and a control sector
    /// narrower than a half turn. Its angular and axial clamp distances are included in the bound.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance or a supplied rectangle is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static bool TryCertifyOnSurfaces(this ICurve3d curve, ISurface3d first, ISurface3d second, double tolerance,
        ParameterInterval? interval = null, Bounds2d? firstDomain = null, Bounds2d? secondDomain = null,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(curve);
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(second);
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        ValidateSupportDomain(first, firstDomain, nameof(firstDomain));
        ValidateSupportDomain(second, secondDomain, nameof(secondDomain));
        cancellationToken.ThrowIfCancellationRequested();

        var range = interval ?? new(curve.DomainStart, curve.DomainEnd);
        if (!(range.Length > 0) || !ContainsGapRange(curve, range))
            return false;

        var remaining = 65_536;
        return CertifySupport(curve, first, firstDomain, range, tolerance, ref remaining, cancellationToken) &&
            CertifySupport(curve, second, secondDomain, range, tolerance, ref remaining, cancellationToken);
    }

    private static bool CertifySupport(ICurve3d curve, ISurface3d surface, Bounds2d? domain, ParameterInterval range,
        double tolerance, ref int remaining, CancellationToken cancellationToken)
    {
        if (domain is { } rectangle && rectangle.U.Length < Math.Tau)
        {
            if (surface is ConeSurface3d boundedCone)
                return --remaining >= 0 && (TryCertifyConeRuling(curve, boundedCone, rectangle, range, tolerance) ||
                    TryCertifyRadialBezier(curve, boundedCone.Frame, boundedCone.RadiusAtOrigin, boundedCone.Slope, rectangle, tolerance));
            if (surface is CylinderSurface3d boundedCylinder)
                return --remaining >= 0 && TryCertifyRadialBezier(curve, boundedCylinder.Frame, boundedCylinder.Radius, 0, rectangle, tolerance);
        }
        if (domain is null && curve.TryBoundAnalyticSupportGap(surface, out var bound, range, cancellationToken) && bound <= tolerance)
            return true;
        var proof = surface switch
        {
            PlanarSurface3d plane => CreatePlaneSupport(plane, domain),
            CylinderSurface3d cylinder => CreateRadialSupport(cylinder.Frame, cylinder.Radius, 0, domain),
            ConeSurface3d cone => CreateRadialSupport(cone.Frame, cone.RadiusAtOrigin, cone.Slope, domain),
            _ => CreateSplineSupport(curve, surface, domain, range, tolerance),
        };
        if (proof is not { } witness)
            return false;
        var spans = CurveTaylorSpan.ReadLiftCurve(curve, range, witness.Origin);
        if (spans.Length == 0)
            return false;

        const int initialPieces = 16;
        const int maxDepth = 24;
        var pending = new Stack<(double Start, double End, int Depth)>();
        foreach (var span in spans)
        {
            var section = new ParameterInterval(Math.Max(range.Min, span.Domain.Min), Math.Min(range.Max, span.Domain.Max));
            var pieces = section.Length > 0 ? initialPieces : 1;
            for (var i = pieces - 1; i >= 0; i--)
                pending.Push((section.Evaluate(i / (double)pieces), section.Evaluate((i + 1d) / pieces), 0));

            while (pending.TryPop(out var part))
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (--remaining < 0)
                    return false;
                var result = witness.Read(span, part.Start, part.End, tolerance, remaining);
                remaining -= result.ExtraPieces;
                if (result.Certified)
                    continue;
                var middle = double.Lerp(part.Start, part.End, .5);
                if (result.EndpointMiss || part.Depth == maxDepth || !(middle > part.Start && middle < part.End))
                    return false;
                pending.Push((middle, part.End, part.Depth + 1));
                pending.Push((part.Start, middle, part.Depth + 1));
            }
        }
        return true;
    }

    private static BSplineSurface? ReadSupportSpline(ISurface3d surface) => surface switch
    {
        BSplineSurface spline => spline,
        OffsetSurface3d { Basis: BSplineSurface spline, ExtendedBasis: null } => spline,
        _ => null,
    };

    private static void ValidateSupportDomain(ISurface3d surface, Bounds2d? domain, string name)
    {
        if (ReadSupportSpline(surface) is { } spline)
        {
            spline.ValidateActiveDomain(domain, name);
            return;
        }
        if (domain is { } bounds &&
            !(bounds.IsValid && bounds.IsBounded && bounds.U.Length > 0 && bounds.V.Length > 0 &&
              double.IsFinite(bounds.U.Length) && double.IsFinite(bounds.V.Length)))
            throw new ArgumentOutOfRangeException(name);
    }

    // A linear interpolant of the endpoint residuals deviates by at most h²/8 times the second derivative bound.
    private static double SupportChordError(double a, double b, double secondCoefficient) =>
        ((((Interval)b - a).Square() / 4) * secondCoefficient).High;

    private static double SupportNorm(Vector value) => Vector.SquareRoot(value.SquaredLength).High;

    private delegate SupportResult ReadSupportPiece(CurveTaylorSpan curve, double start, double end, double limit, int remaining);
    private readonly record struct SupportProof(Point3d Origin, ReadSupportPiece Read);
    private readonly record struct SupportResult(bool Certified, bool EndpointMiss = false, int ExtraPieces = 0);
}
