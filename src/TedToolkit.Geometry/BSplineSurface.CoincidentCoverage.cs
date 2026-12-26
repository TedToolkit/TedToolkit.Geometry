// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts CoverCoincidentSurface and the continuation fold gate in surface/surface/p3.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

/// <summary>Describes the outcome of a coincident surface cover.</summary>
public enum CoincidentSurfaceCoverStatus
{
    /// <summary>No supported mapping proved coincidence within the requested distance.</summary>
    NotProved,
    /// <summary>The covering surface and the parameter map are available.</summary>
    Covered,
    /// <summary>The coincident charts were found but their continuation did not pass the fold check.</summary>
    FoldNotProved,
}

/// <summary>Maps a rectangle on the other surface into the covering surface's chart.</summary>
/// <param name="SourceDomain">The rectangle in the other surface's original UV coordinates.</param>
/// <param name="TargetDomain">The image of the rectangle in the covering chart, which may use lifted periodic coordinates.</param>
/// <param name="SwapAxes">Whether to exchange the input axes before scaling.</param>
/// <param name="ReverseU">Whether the first mapped coordinate decreases.</param>
/// <param name="ReverseV">Whether the second mapped coordinate decreases.</param>
public readonly record struct SurfaceCoverMap(Bounds2d SourceDomain, Bounds2d TargetDomain,
    bool SwapAxes = false, bool ReverseU = false, bool ReverseV = false)
{
    /// <summary>The fractional scaling of the U coordinate after any axis exchange and reversal. Null means affine.</summary>
    /// <remarks>The normalized source fraction t maps to r·t/(1−t+r·t), where r is this value.</remarks>
    public double? ProjectiveRateU { get; internal init; }

    /// <summary>The fractional scaling of the V coordinate after any axis exchange and reversal. Null means affine.</summary>
    /// <remarks>The normalized source fraction t maps to r·t/(1−t+r·t), where r is this value.</remarks>
    public double? ProjectiveRateV { get; internal init; }

    /// <summary>Whether both normalized coordinate maps are affine.</summary>
    public bool IsAffine => ProjectiveRateU is null && ProjectiveRateV is null;

    /// <summary>Whether the map reverses the orientation of the UV chart.</summary>
    public bool ReversesOrientation => SwapAxes ^ ReverseU ^ ReverseV;

    /// <summary>Maps a point in the source rectangle to the covering chart.</summary>
    public Point2d Map(Point2d parameters)
    {
        var u = (parameters.X - SourceDomain.Min.X) / SourceDomain.Width;
        var v = (parameters.Y - SourceDomain.Min.Y) / SourceDomain.Height;
        if (SwapAxes)
            (u, v) = (v, u);
        return new(MapAxis(ReverseU ? 1 - u : u, TargetDomain.U, ProjectiveRateU),
            MapAxis(ReverseV ? 1 - v : v, TargetDomain.V, ProjectiveRateV));
    }

    internal static double MapAxis(double fraction, ParameterInterval target, double? rate)
    {
        if (rate is not { } scale || fraction is 0 or 1)
            return target.Evaluate(fraction);
        var right = scale * fraction;
        return target.Evaluate(right / (1 - fraction + right));
    }
}

/// <summary>The outcome and evidence for a coincident cover of two spline surfaces.</summary>
/// <param name="Status">The operation outcome.</param>
/// <param name="Surface">The covering surface on success.</param>
/// <param name="OtherMap">The map of the requested second rectangle on success.</param>
/// <param name="MaximumGap">A bound on the distance at corresponding points on success.</param>
/// <param name="Fold">The unresolved local fold check when one prevented extension.</param>
public readonly record struct CoincidentSurfaceCover(CoincidentSurfaceCoverStatus Status, BSplineSurface? Surface = null,
    SurfaceCoverMap? OtherMap = null, double? MaximumGap = null, SurfaceFoldCertificate? Fold = null)
{
    internal bool HasRoundedPeriodEndpoints { get; init; }

    /// <summary>The directions in which the mapped rectangle crosses a seam of the covering surface.</summary>
    public SurfaceSeamDirections CrossedSeams { get; init; }
}

public sealed partial class BSplineSurface
{
    /// <summary>Extends this spline's end spans to cover a coincident spline rectangle.</summary>
    /// <param name="other">The spline to cover.</param>
    /// <param name="maximumDistance">The finite nonnegative model-space gap allowed at corresponding parameters.</param>
    /// <param name="otherDomain">The rectangle to cover on the other spline, or its whole active domain.</param>
    /// <param name="cancellationToken">Cancels chart matching, polynomial comparison and the fold check.</param>
    /// <returns>The immutable covering spline, chart mapping and geometric evidence, or a refusal.</returns>
    /// <remarks>Checks affine and fractional-linear axis scaling, reversal and exchange. The control net comparison covers the
    /// entire requested rectangle. The map may cross a periodic seam in either direction.
    /// The gap bound includes rounding of the mapped control data. An enlarged chart also needs a local fold certificate.</remarks>
    /// <exception cref="ArgumentNullException">The other surface is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The distance or requested rectangle is invalid.</exception>
    /// <exception cref="OperationCanceledException">The check was canceled.</exception>
    public CoincidentSurfaceCover CoverCoincidentSurface(BSplineSurface other, double maximumDistance,
        Bounds2d? otherDomain = null, CancellationToken cancellationToken = default) =>
        CoverCoincidentSurface(other, maximumDistance, allowWrappedSeams: true, otherDomain, cancellationToken);

    /// <summary>Covers a coincident spline rectangle with control over seam crossing.</summary>
    /// <param name="other">The spline to cover.</param>
    /// <param name="maximumDistance">The finite nonnegative model-space gap allowed at corresponding parameters.</param>
    /// <param name="allowWrappedSeams">Whether the mapped rectangle may cross a periodic seam.</param>
    /// <param name="otherDomain">The rectangle to cover, or null for the other spline's active rectangle.</param>
    /// <param name="cancellationToken">Cancels chart matching, polynomial comparison and the fold check.</param>
    /// <returns>The immutable covering spline, chart map and gap bound on success, or a refusal.</returns>
    /// <remarks>The chart map is continuous in lifted coordinates. Reduce its periodic coordinates to the
    /// surface's active intervals before evaluation. An enlargement keeps the original periodic intervals.</remarks>
    /// <exception cref="ArgumentNullException">The other surface is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The distance or requested rectangle is invalid.</exception>
    /// <exception cref="OperationCanceledException">The check was canceled.</exception>
    public CoincidentSurfaceCover CoverCoincidentSurface(BSplineSurface other, double maximumDistance,
        bool allowWrappedSeams, Bounds2d? otherDomain = null, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(other);
        if (!(maximumDistance >= 0 && double.IsFinite(maximumDistance)))
            throw new ArgumentOutOfRangeException(nameof(maximumDistance));
        var window = other.ValidateActiveDomain(otherDomain, nameof(otherDomain));
        if (!IsCoverRectangle(window))
            throw new ArgumentOutOfRangeException(nameof(otherDomain));
        return CoverCoincidentCore(other, window, maximumDistance, reverseOrientation: null, cancellationToken, allowWrappedSeams);
    }

    internal CoincidentSurfaceCover CoverCoincidentCore(BSplineSurface other, Bounds2d otherDomain, double maximumDistance,
        bool? reverseOrientation, CancellationToken cancellationToken, bool allowWrappedSeams = true)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (!CanCover(this) || !CanCover(other))
            return default;
        try
        {
            // A cover must contain the middle of the requested chart. Check the
            // authored domain before continuing a chart or projecting any points.
            if (TryRecognizeAnalyticSupport(0, out var exact, cancellationToken) &&
                AnalyticCoverRejects(exact.Support, other.Evaluate(otherDomain.Midpoint.X, otherDomain.Midpoint.Y), maximumDistance))
                return default;

            var periodicity = GetCoverPeriodicity();
            var requested = other.ActiveSurfaceBounds == otherDomain ? other : other.Extract(otherDomain);
            var cropGap = ReferenceEquals(requested, other) ? 0 : other.CoverGap(requested, otherDomain, cancellationToken);
            if (!(cropGap <= maximumDistance))
                return default;
            if (reverseOrientation != true)
            {
                var same = TryCandidate(new(otherDomain, otherDomain));
                if (same.Status != CoincidentSurfaceCoverStatus.NotProved)
                    return same;
            }
            foreach (var map in InferCoverMaps(requested, maximumDistance, periodicity, cancellationToken))
            {
                if (reverseOrientation is { } reversed && map.ReversesOrientation != reversed)
                    continue;
                var result = TryCandidate(map);
                if (result.Status != CoincidentSurfaceCoverStatus.NotProved)
                    return result;
            }

            CoincidentSurfaceCover TryCandidate(SurfaceCoverMap candidate)
            {
                try
                {
                    return CheckCover(requested, candidate, maximumDistance, cropGap, periodicity, allowWrappedSeams, cancellationToken);
                }
                catch (Exception error) when (error is ArgumentException or ArithmeticException)
                {
                    return default;
                }
            }
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException)
        {
            // Neither input changes if a candidate cannot be constructed in double precision.
        }
        return default;

        static bool CanCover(BSplineSurface surface) =>
            surface.DegreeU <= MaximumDeviationDegree && surface.DegreeV <= MaximumDeviationDegree &&
            IsClamped(surface.KnotsU, surface.DegreeU, surface.ControlPointCountU) &&
            IsClamped(surface.KnotsV, surface.DegreeV, surface.ControlPointCountV);
    }

    // surface/surface/p3.rs::analytic_far_from uses the whole support, not the
    // parameter rectangle. A nonzero cone slope can also describe the other nappe.
    internal static bool AnalyticCoverRejects(ISurface3d support, Point3d point, double tolerance)
    {
        var far = Math.Max(1000 * tolerance, 10 * Brep.DefaultTolerance);
        var distance = support switch
        {
            PlanarSurface3d plane => point.OffsetFrom(plane.Origin).Dot(plane.Normal),
            CylinderSurface3d cylinder => Radial(cylinder.Frame).Radius - cylinder.Radius,
            SphereSurface3d sphere => point.OffsetFrom(sphere.Frame.Origin).Length - sphere.Radius,
            TorusSurface3d torus => TubeGap(torus),
            _ => double.NaN,
        };
        return double.IsFinite(distance) && double.IsFinite(far) && Math.Abs(distance) > far;

        (double Radius, double Height) Radial(Frame3d frame)
        {
            var delta = point.OffsetFrom(frame.Origin);
            var axis = frame.ZAxis;
            var height = delta.Dot(axis);
            return (delta.Subtract(axis.Scale(height)).Length, height);
        }

        double TubeGap(TorusSurface3d torus)
        {
            var (radius, height) = Radial(torus.Frame);
            return double.Hypot(radius - torus.MajorRadius, height) - torus.MinorRadius;
        }
    }

    internal SurfaceSeamDirections GetCoverPeriodicity() =>
        (IsPeriodic(SurfaceParameterAxis.U) ? SurfaceSeamDirections.U : SurfaceSeamDirections.None) |
        (IsPeriodic(SurfaceParameterAxis.V) ? SurfaceSeamDirections.V : SurfaceSeamDirections.None);

    private IEnumerable<SurfaceCoverMap> InferCoverMaps(BSplineSurface other, double tolerance, SurfaceSeamDirections periodicity,
        CancellationToken cancellationToken)
    {
        var active = ActiveSurfaceBounds;
        var source = other.ActiveSurfaceBounds;
        var periodU = (periodicity & SurfaceSeamDirections.U) != 0;
        var periodV = (periodicity & SurfaceSeamDirections.V) != 0;
        var extendU = periodU ? 0 : 100 * active.Width;
        var extendV = periodV ? 0 : 100 * active.Height;
        var search = new Bounds2d(active.Min.X - extendU, active.Min.Y - extendV,
            active.Max.X + extendU, active.Max.Y + extendV);
        if (!IsCoverRectangle(search))
            yield break;
        var continuation = new PeriodicSplineSurface3d(this).WithPeriodicAxes(periodU, periodV).WithBoundaryContinuation();
        var projector = new SurfaceProjector(continuation, search, periodU ? active.U : null, periodV ? active.V : null);
        var (point, du, dv) = other.EvaluateWithDerivatives(source.Midpoint.X, source.Midpoint.Y);
        if (!projector.TryProject(point, out var center, tolerance, active.Midpoint))
            yield break;
        var (_, u, v) = continuation.EvaluateWithDerivatives(center.Parameters.X, center.Parameters.Y);
        if (!SurfaceProjector.TryStep(u, v, du.Scale(source.Width), 0, out var inputU) ||
            !SurfaceProjector.TryStep(u, v, dv.Scale(source.Height), 0, out var inputV))
            yield break;
        // Which mapped input direction follows which chart axis? The complete net
        // comparison below verifies the inferred map and rejects residual skew.
        var swap = Math.Abs(inputU.Y / active.Height * (inputV.X / active.Width)) >
                   Math.Abs(inputU.X / active.Width * (inputV.Y / active.Height));
        var slopeU = swap ? inputV.X : inputU.X;
        var slopeV = swap ? inputU.Y : inputV.Y;
        var um = center.Parameters.X;
        var vm = center.Parameters.Y;
        var target = new Bounds2d(SnapCover(um - .5 * Math.Abs(slopeU), _knotsU, active.Width, periodU),
            SnapCover(vm - .5 * Math.Abs(slopeV), _knotsV, active.Height, periodV),
            SnapCover(um + .5 * Math.Abs(slopeU), _knotsU, active.Width, periodU),
            SnapCover(vm + .5 * Math.Abs(slopeV), _knotsV, active.Height, periodV));
        if (IsCoverRectangle(target))
            yield return new(source, target, swap, slopeU < 0, slopeV < 0);
        if (ReadProjectiveCoverMap(other, projector, center.Parameters, swap, periodU, periodV, tolerance,
                cancellationToken) is { } projective)
            yield return projective;
    }

    internal CoincidentSurfaceCover CheckCoincidentCoverMap(BSplineSurface other, SurfaceCoverMap map, double maximumDistance,
        CancellationToken cancellationToken) =>
        CheckCover(other, map, maximumDistance, 0, GetCoverPeriodicity(), allowWrappedSeams: false, cancellationToken);

    private CoincidentSurfaceCover CheckCover(BSplineSurface other, SurfaceCoverMap map, double tolerance, double cropGap,
        SurfaceSeamDirections periodicity, bool allowWrappedSeams, CancellationToken cancellationToken)
    {
        var source = map.SourceDomain;
        var target = map.TargetDomain;
        var natural = ActiveSurfaceBounds;
        var periodU = (periodicity & SurfaceSeamDirections.U) != 0;
        var periodV = (periodicity & SurfaceSeamDirections.V) != 0;
        var piecesU = SplitCoverAxis(target.U, natural.U, periodU);
        var piecesV = SplitCoverAxis(target.V, natural.V, periodV);
        if (piecesU.Length == 0 || piecesV.Length == 0)
            return default;
        var crossed = (piecesU.Length > 1 ? SurfaceSeamDirections.U : SurfaceSeamDirections.None) |
                      (piecesV.Length > 1 ? SurfaceSeamDirections.V : SurfaceSeamDirections.None);
        if (!allowWrappedSeams && crossed != SurfaceSeamDirections.None)
            return default;
        // Reject a mismatched hypothesis before constructing a continued control net.
        foreach (var u in new[] { .5, 0, 1 })
            foreach (var v in new[] { .5, 0, 1 })
            {
                cancellationToken.ThrowIfCancellationRequested();
                var a = new Point2d(source.U.Evaluate(u), source.V.Evaluate(v));
                var b = map.Map(a);
                var bu = periodU ? PeriodicParameterMath.WrapInto(b.X, natural.U) : b.X;
                var bv = periodV ? PeriodicParameterMath.WrapInto(b.Y, natural.V) : b.Y;
                var p = EvaluateContinuedEndSpans(bu, bv, 0, [],
                    b.X == target.Max.X ? SplineKnotSide.Left : SplineKnotSide.Right,
                    b.Y == target.Max.Y ? SplineKnotSide.Left : SplineKnotSide.Right);
                if (!(p.OffsetFrom(other.Evaluate(a.X, a.Y)).Length <= tolerance))
                    return default;
            }
        var extent = natural.Union(target);
        var union = new Bounds2d(periodU ? natural.U : extent.U, periodV ? natural.V : extent.V);
        var cover = union == natural ? this : ContinueCoverBounds(union);
        if (cover is null || union != natural && (cover.GetCoverPeriodicity() & periodicity) != periodicity)
            return default;
        var aligned = map.SwapAxes ? other.SwapUV() : other;
        if (map.ReverseU)
            aligned = aligned.ReverseU();
        if (map.ReverseV)
            aligned = aligned.ReverseV();
        if (WriteCoverForm(other, aligned, map, cancellationToken) is not { } proof || !(proof.StorageGap <= tolerance))
            return default;
        var (written, mapGap) = proof;
        var gap = ((Interval)MeasureCoverPieces(cover, written, piecesU, piecesV, cancellationToken))
            .TightAdd(cropGap).TightAdd(mapGap).High;
        if (!(gap <= tolerance))
            return default;
        if (union != natural)
        {
            var fold = CertifyEndSpanFolds(natural, union, cancellationToken);
            if (fold.IsProved)
                fold = cover.CertifyEndSpanFolds(natural, union, cancellationToken);
            if (!fold.IsProved)
                return new(CoincidentSurfaceCoverStatus.FoldNotProved, Fold: fold);
        }
        var reported = new Bounds2d(piecesU is [{ RoundedEndpoint: false } singleU] ? singleU.Window : target.U,
            piecesV is [{ RoundedEndpoint: false } singleV] ? singleV.Window : target.V);
        return new(CoincidentSurfaceCoverStatus.Covered, cover, map with { TargetDomain = reported }, gap)
        {
            CrossedSeams = crossed,
            HasRoundedPeriodEndpoints = piecesU.Any(piece => piece.RoundedEndpoint) || piecesV.Any(piece => piece.RoundedEndpoint),
        };
    }

    private static (BSplineSurface Form, double StorageGap)? WriteCoverForm(BSplineSurface source, BSplineSurface ordered,
        SurfaceCoverMap map, CancellationToken cancellationToken)
    {
        if (map.IsAffine)
        {
            var aligned = ordered.Reparameterize(map.TargetDomain);
            var (u, v) = map.SwapAxes ? (map.SourceDomain.V, map.SourceDomain.U) : (map.SourceDomain.U, map.SourceDomain.V);
            if (HasExactMappedKnots(map.SwapAxes ? source.KnotsV : source.KnotsU, aligned.KnotsU, u, map.TargetDomain.U, map.ReverseU) &&
                HasExactMappedKnots(map.SwapAxes ? source.KnotsU : source.KnotsV, aligned.KnotsV, v, map.TargetDomain.V, map.ReverseV))
                return (aligned, 0);
        }
        return WriteRoundedCoverForm(source, ordered, map, cancellationToken);
    }

    private BSplineSurface? ContinueCoverBounds(Bounds2d target)
    {
        var surface = this;
        for (var i = 0; i < 4; i++)
        {
            var alongU = i < 2;
            var atStart = (i & 1) == 0;
            var knots = alongU ? surface._knotsU : surface._knotsV;
            var degree = alongU ? surface.DegreeU : surface.DegreeV;
            var boundary = atStart ? knots[0] : knots[^1];
            var interval = alongU ? target.U : target.V;
            var end = atStart ? interval.Min : interval.Max;
            if (end == boundary)
                continue;
            var firstInside = atStart ? knots[degree + 1] : knots[^(degree + 2)];
            if (surface.BuildCertifiedContinuation(alongU, atStart, end, boundary, firstInside,
                    CertifiedSurfaceContinuation.Natural).Surface is not { } grown)
                return null;
            surface = grown;
        }
        return surface;
    }

    private double CoverGap(BSplineSurface other, Bounds2d domain, CancellationToken cancellationToken)
    {
        if (DegreeU == other.DegreeU && DegreeV == other.DegreeV && KnotsU.SequenceEqual(other.KnotsU) &&
            KnotsV.SequenceEqual(other.KnotsV) && ControlPoints.SequenceEqual(other.ControlPoints) && Weights.SequenceEqual(other.Weights))
            return 0;
        if (Weights.IsEmpty && other.Weights.IsEmpty && domain == ActiveSurfaceBounds && domain == other.ActiveSurfaceBounds)
            return GetCertifiedDeviationBound(other, cancellationToken);
        var u = CommonPatchCuts(_knotsU, other._knotsU, domain.U);
        var v = CommonPatchCuts(_knotsV, other._knotsV, domain.V);
        var maximum = 0d;
        for (var i = 1; i < u.Length; i++)
            for (var j = 1; j < v.Length; j++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var cell = new Bounds2d(u[i - 1], v[j - 1], u[i], v[j]);
                var spanU = SplineBasis.FindSpan(_knotsU, DegreeU, cell.Min.X);
                var spanV = SplineBasis.FindSpan(_knotsV, DegreeV, cell.Min.Y);
                var origin = _controlPoints[(spanU - DegreeU) * _countV + spanV - DegreeV];
                var a = ReadPatch(this, spanU, spanV);
                var b = ReadPatch(other, SplineBasis.FindSpan(other._knotsU, other.DegreeU, cell.Min.X),
                    SplineBasis.FindSpan(other._knotsV, other.DegreeV, cell.Min.Y));
                var wa = a.Weight ?? OffsetPolynomial.Constant(1);
                var wb = b.Weight ?? OffsetPolynomial.Constant(1);
                var bound = wa.Bounds.TightMultiply(wb.Bounds);
                if (!(bound.Low > 0))
                    return double.PositiveInfinity;
                var difference = a.Numerator.Multiply(wb).Subtract(b.Numerator.Multiply(wa)).Bounds;
                maximum = Math.Max(maximum, difference.ScaledLength().TightDivide(bound).High);

                OffsetPolynomialPatch ReadPatch(BSplineSurface spline, int su, int sv) =>
                    OffsetPolynomialPatch.Read(ExtractSectionControls(spline, cell, su, sv, origin, 1),
                        spline.DegreeU, spline.DegreeV, !spline.Weights.IsEmpty);
            }
        return maximum;
    }

    private static bool IsCoverRectangle(Bounds2d bounds) =>
        bounds.Width > 0 && double.IsFinite(bounds.Width) && bounds.Height > 0 && double.IsFinite(bounds.Height);

    private static bool HasExactMappedKnots(ReadOnlySpan<double> source, ReadOnlySpan<double> target,
        ParameterInterval original, ParameterInterval mapped, bool reverse)
    {
        if (!reverse && source.SequenceEqual(target))
            return true;
        var (a, b) = reverse ? (original.Max, original.Min) : (original.Min, original.Max);
        for (var i = 0; i < source.Length; i++)
        {
            var knot = source[reverse ? source.Length - 1 - i : i];
            if (knot != a && knot != b &&
                !ExactVectorAlignment.HaveSameAffineParameter(knot, a, b, target[i], mapped.Min, mapped.Max))
                return false;
        }
        return true;
    }

    private static double SnapCover(double value, ReadOnlySpan<double> knots, double width, bool periodic)
    {
        if (double.IsFinite(value))
        {
            var roundoff = CertifiedGeometry.Gamma(128) * Math.Max(Math.Abs(value), width);
            foreach (var knot in knots)
            {
                var alias = periodic ? knot + Math.Round((value - knot) / width) * width : knot;
                if (Math.Abs(alias - value) <= roundoff)
                    return alias;
            }
        }
        return value;
    }
}
