// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts heal/gap.rs::GapFunction::{crv_srf,srf_srf,build_sample_set,evaluate_to_surface}.

namespace TedToolkit.Geometry;

/// <summary>Controls sampling and continuation of a directed gap to a surface.</summary>
/// <param name="SampleCountU">The requested number of sites on the first axis. Zero uses 20.</param>
/// <param name="SampleCountV">The requested number of sites on the second axis for a source surface. Zero uses 20.</param>
/// <param name="DistanceTolerance">The model-space tolerance controlling seeded-drop acceptance. Null uses 2e-5.</param>
/// <param name="StopAbove">A finite nonnegative distance. The first gap strictly above it ends the scan.</param>
public readonly record struct SurfaceGapOptions(int SampleCountU = 0, int SampleCountV = 0,
    double? DistanceTolerance = null, double? StopAbove = null);

/// <summary>A source point and its matched witness on the target surface.</summary>
/// <typeparam name="TParameters">A curve parameter or a pair of surface parameters.</typeparam>
/// <param name="Parameters">The original source parameters.</param>
/// <param name="Point">The sampled source point.</param>
/// <param name="Target">The corresponding target surface point and UV parameters.</param>
/// <param name="IsBoundaryDrop">Whether the drop hits the target boundary at a non-normal direction.</param>
public readonly record struct SurfaceGapSample<TParameters>(TParameters Parameters, Point3d Point,
    SurfacePointDrop Target, bool IsBoundaryDrop);

/// <summary>Extrema measured over the visited portion of a gap grid.</summary>
/// <typeparam name="TParameters">A curve parameter or a pair of surface parameters.</typeparam>
/// <param name="Minimum">The first witness with the smallest measured separation.</param>
/// <param name="Maximum">The first witness with the largest measured separation.</param>
/// <param name="SamplesEvaluated">The number of paired sites visited.</param>
/// <param name="AllDropsNormal">Whether no visited site required a non-normal boundary drop.</param>
/// <param name="ExceededLimit">Whether a visited gap exceeded the optional stopping distance.</param>
public readonly record struct SurfaceGapResult<TParameters>(SurfaceGapSample<TParameters> Minimum,
    SurfaceGapSample<TParameters> Maximum, int SamplesEvaluated, bool AllDropsNormal, bool ExceededLimit);

/// <summary>Measures directed separation to an affine plane or a tensor-product spline surface.</summary>
public static class SurfaceGapQueries
{
    private const double DefaultDistanceTolerance = 2e-5;
    private const double ParameterZero = 1.2e-8;
    private const double BoundaryZero = 1e-12;
    private const int MaximumSamples = 1 << 22;
    private static readonly double NormalLimit = Math.Sin(Math.PI / 360);

    /// <summary>Samples a bounded curve and measures its separation from a target surface.</summary>
    /// <param name="source">The curve to sample.</param>
    /// <param name="target">The spline surface or affine plane used for point drops.</param>
    /// <param name="result">The measured extrema and their curve and surface parameters on success.</param>
    /// <param name="sourceInterval">The positive sample interval, or null for the curve's natural interval.</param>
    /// <param name="targetDomain">The drop rectangle. Null uses the spline's active domain or the whole affine plane.</param>
    /// <param name="options">The sample count, drop tolerance and optional early exit.</param>
    /// <param name="cancellationToken">Cancels sampling between sites.</param>
    /// <returns>True when a surface witness was found for each visited sample.</returns>
    /// <remarks>Polynomial and rational B-splines are sampled on the ends and center of every modeled knot span.
    /// An analytic line uses a single span. Other curve definitions use uniform sampling in their own parameters.
    /// The extrema are estimates over the sampled sites.</remarks>
    /// <exception cref="ArgumentNullException">The source or target is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">An interval, rectangle, or sampling option is invalid.</exception>
    /// <exception cref="NotSupportedException">The target has no supported point-drop solver.</exception>
    /// <exception cref="ArithmeticException">A required evaluation exceeds double precision.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static bool TrySampleSurfaceGaps(this ICurve3d source, ISurface3d target, out SurfaceGapResult<double> result,
        ParameterInterval? sourceInterval = null, Bounds2d? targetDomain = null, SurfaceGapOptions options = default,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(source);
        var (bounds, tolerance) = ValidateTarget(target, targetDomain, options);
        var range = CurveGapQueries.ValidateInterval(source, sourceInterval, nameof(sourceInterval));
        var sites = SampleCurveParameters(source, range, options.SampleCountU);
        var ownTrace = source is CurveOnSurface trace && target is BSplineSurface splineTarget && SameSpline(trace.Surface, splineTarget)
            ? trace : null;
        return TryScan(Samples(), target, bounds, tolerance, options.StopAbove, out result, cancellationToken);

        IEnumerable<(double Parameters, Point3d Point, Point2d? ExactUv, bool StartsRow)> Samples()
        {
            foreach (var t in sites)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var side = CurveGapQueries.SampleSide(source, range, t);
                var point = source.Evaluate(t, side);
                var uv = ownTrace is null ? (Point2d?)null : ownTrace.SurfaceDomain.Clamp(ownTrace.EvaluateUv(t, side));
                yield return (t, point, uv, false);
            }
        }
    }

    /// <summary>Samples a rectangular portion of a surface and measures its separation from a target surface.</summary>
    /// <param name="source">The surface to sample.</param>
    /// <param name="sourceDomain">The finite positive rectangle to sample in the source's original chart.</param>
    /// <param name="target">The spline surface or affine plane used for point drops.</param>
    /// <param name="result">The measured extrema and paired UV witnesses on success.</param>
    /// <param name="targetDomain">The drop rectangle. Null uses the spline's active domain or the whole affine plane.</param>
    /// <param name="options">The sample counts, drop tolerance and optional early exit.</param>
    /// <param name="cancellationToken">Cancels sampling between sites.</param>
    /// <returns>True when a surface witness was found for each visited sample.</returns>
    /// <remarks>U varies fastest. A spline source is sampled at the ends and center of every included span on both axes.
    /// An affine plane uses a single span per axis. The extrema are estimates over the sampled sites.</remarks>
    /// <exception cref="ArgumentNullException">The source or target is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">An interval, rectangle, or sampling option is invalid.</exception>
    /// <exception cref="NotSupportedException">The target has no supported point-drop solver.</exception>
    /// <exception cref="ArithmeticException">A required evaluation exceeds double precision.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static bool TrySampleSurfaceGaps(this ISurface3d source, Bounds2d sourceDomain, ISurface3d target,
        out SurfaceGapResult<Point2d> result, Bounds2d? targetDomain = null, SurfaceGapOptions options = default,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(source);
        ValidateRectangle(sourceDomain, nameof(sourceDomain));
        var (bounds, tolerance) = ValidateTarget(target, targetDomain, options);
        var spline = source as BSplineSurface;
        spline?.ValidateActiveDomain(sourceDomain, nameof(sourceDomain));
        var useKnots = source is BSplineSurface or PlanarSurface3d;
        var us = CreateAxis(sourceDomain.U, options.SampleCountU, spline is null ? [] : spline.KnotsU, useKnots);
        var vs = CreateAxis(sourceDomain.V, options.SampleCountV, spline is null ? [] : spline.KnotsV, useKnots);
        if ((long)us.Length * vs.Length > MaximumSamples)
            throw new ArgumentOutOfRangeException(nameof(options), "The gap grid has too many samples.");
        return TryScan(Samples(), target, bounds, tolerance, options.StopAbove, out result, cancellationToken);

        IEnumerable<(Point2d Parameters, Point3d Point, Point2d? ExactUv, bool StartsRow)> Samples()
        {
            foreach (var v in vs)
                for (var i = 0; i < us.Length; i++)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    yield return (new(us[i], v), source.Evaluate(us[i], v), null, i == 0);
                }
        }
    }

    private static bool TryScan<TParameters>(IEnumerable<(TParameters Parameters, Point3d Point, Point2d? ExactUv, bool StartsRow)> sites,
        ISurface3d target, Bounds2d? bounds, double tolerance, double? stopAbove, out SurfaceGapResult<TParameters> result,
        CancellationToken cancellationToken)
    {
        result = default;
        SurfaceGapSample<TParameters> minimum = default, maximum = default;
        var count = 0;
        var allNormal = true;
        Point2d? seed = null, rowStart = null;
        foreach (var (parameters, point, exact, startsRow) in sites)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (startsRow)
                seed = rowStart;
            if (!point.IsFinite)
                throw new ArithmeticException("A gap sample has no finite position.");
            if (!TryDrop(target, bounds, point, exact, seed, tolerance, out var drop))
                return false;
            seed = drop.Parameters;
            if (startsRow)
                rowStart = seed;
            var boundary = IsBoundaryDrop(target, bounds, point, drop);
            var sample = new SurfaceGapSample<TParameters>(parameters, point, drop, boundary);

            if (count == 0 || drop.Distance < minimum.Target.Distance)
                minimum = sample;
            if (count++ == 0 || drop.Distance > maximum.Target.Distance)
                maximum = sample;
            allNormal &= !boundary;
            if (stopAbove is { } limit && drop.Distance > limit)
            {
                result = new(minimum, maximum, count, allNormal, true);
                return true;
            }
        }
        result = new(minimum, maximum, count, allNormal, false);
        return count > 0;
    }

    private static bool TryDrop(ISurface3d target, Bounds2d? bounds, Point3d point, Point2d? exact, Point2d? seed, double tolerance,
        out SurfacePointDrop drop)
    {
        if (target is PlanarSurface3d plane)
            return plane.TryDropPoint(point, out drop, bounds);

        var spline = (BSplineSurface)target;
        var domain = bounds!.Value;
        if (exact is { } uv && domain.Contains(uv) && spline.Evaluate(uv.X, uv.Y) == point)
        {
            drop = new(uv, point, 0, false);
            return true;
        }
        if (seed is { } hint && spline.TryDropPointFromSeed(point, domain, hint, out drop) &&
            drop.Distance <= tolerance * 100 && (drop.Distance <= tolerance || !domain.IsOnBoundary(drop.Parameters, BoundaryZero)))
            return true;

        return spline.TryDropPoint(point, out drop, domain);
    }

    internal static bool IsBoundaryDrop(ISurface3d target, Bounds2d? bounds, Point3d point, SurfacePointDrop drop)
    {
        if (bounds is not { } domain || !domain.IsOnBoundary(drop.Parameters, BoundaryZero) || drop.Distance < BoundaryZero)
            return false;
        var p = drop.Parameters;
        var (_, du, dv) = target switch
        {
            BSplineSurface spline => spline.EvaluateWithDerivatives(p.X, p.Y, SplineKnotSide.Left, SplineKnotSide.Left),
            _ => target.EvaluateWithDerivatives(p.X, p.Y),
        };
        var direction = drop.Point.OffsetFrom(point).Divide(drop.Distance);
        return !IsPerpendicular(du, direction) || !IsPerpendicular(dv, direction);

        static bool IsPerpendicular(Vector3d tangent, Vector3d direction) =>
            tangent.TryNormalizeDirection(out var unit) && Math.Abs(unit.Dot(direction)) < NormalLimit;
    }

    internal static double[] SampleCurveParameters(ICurve3d source, ParameterInterval range, int sampleCount = 0) => source switch
    {
        BSplineCurve spline => CreateAxis(range, sampleCount, spline.Knots, useKnots: true),
        HomogeneousBSplineCurve homogeneous => CreateAxis(range, sampleCount, homogeneous.Knots, useKnots: true),
        Line3d or LineSegment3d => CreateAxis(range, sampleCount, [], useKnots: true),
        _ => CreateAxis(range, sampleCount, [], useKnots: false),
    };

    private static double[] CreateAxis(ParameterInterval interval, int requested, ReadOnlySpan<double> knots, bool useKnots)
    {
        if (!(interval.Length > 0 && double.IsFinite(interval.Length)))
            throw new ArgumentOutOfRangeException(nameof(interval), "Gap sampling requires a finite positive interval.");
        var count = requested == 0 ? 20 : requested;
        if (!useKnots)
        {
            if (count == 1)
                return [interval.Max];
            var values = new double[count];
            for (var i = 0; i < count; i++)
                values[i] = interval.Evaluate(i / (count - 1d));
            return values;
        }

        var breaks = new List<double> { interval.Min };
        foreach (var knot in knots)
            if (knot > breaks[^1] && knot - interval.Min > ParameterZero && interval.Max - knot > ParameterZero)
                breaks.Add(knot);
        breaks.Add(interval.Max);

        var spanCount = breaks.Count - 1;
        var perSpan = Math.Max(2, (count - 1 + (long)spanCount - 1) / spanCount);
        perSpan += perSpan % 2;
        var size = spanCount * perSpan + 1;
        if (size > MaximumSamples)
            throw new ArgumentOutOfRangeException(nameof(requested), "The spline sample grid is too large.");
        var samples = new double[(int)size];
        samples[0] = interval.Min;
        var index = 1;
        for (var span = 0; span < spanCount; span++)
            for (var i = 1; i <= perSpan; i++)
                samples[index++] = double.Lerp(breaks[span], breaks[span + 1], i / (double)perSpan);
        return samples;
    }

    private static (Bounds2d? Bounds, double Tolerance) ValidateTarget(ISurface3d target, Bounds2d? domain, SurfaceGapOptions options)
    {
        ArgumentNullException.ThrowIfNull(target);
        var tolerance = options.DistanceTolerance ?? DefaultDistanceTolerance;
        if (options.SampleCountU is < 0 or > MaximumSamples || options.SampleCountV is < 0 or > MaximumSamples ||
            !(tolerance >= 0 && double.IsFinite(tolerance)) ||
            options.StopAbove is { } stop && !(stop >= 0 && double.IsFinite(stop)))
            throw new ArgumentOutOfRangeException(nameof(options));
        var bounds = target switch
        {
            BSplineSurface spline => spline.ValidateActiveDomain(domain, nameof(domain)),
            PlanarSurface3d => domain,
            _ => throw new NotSupportedException("Gap sampling supports drops onto affine planes and spline surfaces."),
        };
        if (bounds is { } rectangle)
            ValidateRectangle(rectangle, nameof(domain));
        return (bounds, tolerance);
    }

    private static void ValidateRectangle(Bounds2d bounds, string parameterName)
    {
        if (!bounds.IsBounded || !(bounds.Width > 0 && bounds.Height > 0) ||
            !double.IsFinite(bounds.Width) || !double.IsFinite(bounds.Height))
            throw new ArgumentOutOfRangeException(parameterName, "The rectangle must have finite positive sides.");
    }

    private static bool SameSpline(BSplineSurface first, BSplineSurface second) => ReferenceEquals(first, second) ||
        first.DegreeU == second.DegreeU && first.DegreeV == second.DegreeV &&
        first.KnotsU.SequenceEqual(second.KnotsU) && first.KnotsV.SequenceEqual(second.KnotsV) &&
        first.ControlPoints.SequenceEqual(second.ControlPoints) && first.Weights.SequenceEqual(second.Weights);
}
