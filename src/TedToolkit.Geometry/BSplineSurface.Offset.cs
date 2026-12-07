// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts SolidCore's nurbs/srf_offset.rs and the offset sampling in nurbs/srf_adv/p1.rs.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private const int OffsetDegree = 3;
    private const int OffsetPatchSegmentLimit = 1000;
    private const int OffsetGridTarget = 10_000;

    /// <summary>Approximates a signed offset along the oriented surface normal.</summary>
    /// <param name="distance">A finite signed distance in model units. A positive value follows U crossed with V.</param>
    /// <param name="tolerance">A finite positive model-space tolerance used to choose samples and simplify the fit.</param>
    /// <param name="parameterization">How the offset samples are assigned parameters.</param>
    /// <returns>A spline offset. The inherited mode of a rebuilt sweep uses its natural intervals.</returns>
    /// <remarks>
    /// The free-form approximation uses sampled normal displacement and may have approximation error between samples.
    /// Only inherited parameterization keeps the original sample parameters.
    /// Planar patches translate their controls or rebuild from corners. Recognized revolutions
    /// and extrusions of a planar profile offset that profile before rebuilding the surface.
    /// </remarks>
    /// <exception cref="ArgumentOutOfRangeException">The distance, tolerance, or parameterization is invalid.</exception>
    /// <exception cref="ArithmeticException">The samples, normal directions, or fitted net cannot be computed.</exception>
    public BSplineSurface ApproximateOffset(double distance, double tolerance,
        SurfaceOffsetParameterization parameterization = SurfaceOffsetParameterization.Inherited) =>
        ApproximateOffset(distance, tolerance, parameterization, new());

    /// <summary>Approximates a signed spline surface offset with explicit fitting and classification options.</summary>
    /// <param name="distance">A finite signed distance in model units along the oriented normal.</param>
    /// <param name="tolerance">A finite positive model-space fitting tolerance.</param>
    /// <param name="parameterization">How the offset samples are assigned parameters.</param>
    /// <param name="options">The requested fitting degrees and offset behavior.</param>
    /// <param name="cancellationToken">Cancels grid sampling and refinement or fitting of a swept profile.</param>
    /// <returns>The offset spline. Analytic branches use their natural degrees and reparameterized free-form fits are bicubic.</returns>
    /// <remarks>The conditioned inherited fit checks the sampled cell edges and centers. It has a finite refinement and sample budget.</remarks>
    /// <exception cref="ArgumentNullException">The options are null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">An input or option is out of range.</exception>
    /// <exception cref="ArithmeticException">A usable sampled fit cannot be formed within the numerical or grid limits.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public BSplineSurface ApproximateOffset(double distance, double tolerance, SurfaceOffsetParameterization parameterization,
        SplineSurfaceOffsetOptions options, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(options);
        if (!double.IsFinite(distance))
            throw new ArgumentOutOfRangeException(nameof(distance));
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        if (parameterization is < SurfaceOffsetParameterization.Inherited or > SurfaceOffsetParameterization.Uniform)
            throw new ArgumentOutOfRangeException(nameof(parameterization));
        if (options.DegreeU is < 1 or > short.MaxValue || options.DegreeV is < 1 or > short.MaxValue ||
            options.ClassificationTolerance is { } eps && !(eps >= 0 && double.IsFinite(eps)))
            throw new ArgumentOutOfRangeException(nameof(options));

        cancellationToken.ThrowIfCancellationRequested();
        var classificationTolerance = options.ClassificationTolerance ?? Math.Min(10 * tolerance, double.MaxValue);
        var source = Extract(ActiveSurfaceBounds);
        if (source.TryOffsetPlanarNet(distance, classificationTolerance, parameterization, out var plane))
            return plane;
        if (source.TryOffsetSweptProfile(distance, tolerance, classificationTolerance, parameterization, options, cancellationToken, out var sweep))
            return sweep;
        return source.FitFreeformOffset(distance, tolerance, parameterization, options, cancellationToken);
    }

    /// <summary>Estimates second-partial magnitudes for choosing the density of offset samples.</summary>
    /// <param name="distance">A finite signed distance in model units.</param>
    /// <returns>The sampled maxima for UU, UV, and VV in the original parameterization.</returns>
    /// <remarks>Each component samples the source partial magnitude plus the signed distance times the normal partial magnitude, with a floor of zero. Singular samples do not contribute.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The distance is nonfinite.</exception>
    /// <exception cref="ArithmeticException">A sampled estimate exceeds the finite double range.</exception>
    public (double UU, double UV, double VV) EstimateOffsetSecondPartialMagnitudes(double distance)
    {
        if (!double.IsFinite(distance))
            throw new ArgumentOutOfRangeException(nameof(distance));
        var rectangle = ActiveSurfaceBounds;
        var u = ReadSpans(_knotsU, DegreeU, rectangle.U);
        var v = ReadSpans(_knotsV, DegreeV, rectangle.V);
        var maxima = default(OffsetSecondPartials);
        var scaledDistance = ScaledNumber.From(distance);
        for (var i = 0; i < u.Length; i++)
            for (var j = 0; j < v.Length; j++)
                maxima = maxima.Maximum(SampleOffsetSecondPartials(u[i].Interval, v[j].Interval,
                    i == 0 ? 0 : 1, j == 0 ? 0 : 1, scaledDistance, normalized: false));
        return (ToFiniteMeasure(maxima.UU), ToFiniteMeasure(maxima.UV), ToFiniteMeasure(maxima.VV));
    }

    private OffsetSecondPartials SampleOffsetSecondPartials(ParameterInterval u, ParameterInterval v,
        int firstU, int firstV, ScaledNumber distance, bool normalized)
    {
        var maxima = default(OffsetSecondPartials);
        Span<SurfaceTaylorControl> partials = stackalloc SurfaceTaylorControl[9];
        var du = u.Length / DegreeU;
        var dv = v.Length / DegreeV;
        for (var i = firstU; i <= DegreeU; i++)
            for (var j = firstV; j <= DegreeV; j++)
            {
                var a = i == DegreeU ? u.Max : u.Min + i * du;
                var b = j == DegreeV ? v.Max : v.Min + j * dv;
                const SplineKnotSide left = SplineKnotSide.Left;
                const SplineKnotSide right = SplineKnotSide.Right;
                EvaluateDerivativeGridCore(a, b, new(3, 3, TotalOrder: true),
                    i == DegreeU ? left : right, j == DegreeV ? left : right, [], partials);
                if (!TryDifferentiateNormal(partials, out var normal))
                    continue;
                maxima = maxima.Maximum(new(
                    partials[6].Coordinates.Length.Add(distance.Multiply(normal.UU.Length)),
                    partials[4].Coordinates.Length.Add(distance.Multiply(normal.UV.Length)),
                    partials[1].Coordinates.Length.Add(distance.Multiply(normal.VV.Length))));
            }
        if (!normalized)
            return maxima;
        var widthU = ScaledNumber.From(u.Length);
        var widthV = ScaledNumber.From(v.Length);
        return new(maxima.UU.Multiply(widthU.Multiply(widthU)), maxima.UV.Multiply(widthU.Multiply(widthV)),
            maxima.VV.Multiply(widthV.Multiply(widthV)));
    }

    private BSplineSurface FitFreeformOffset(double distance, double tolerance, SurfaceOffsetParameterization mode,
        SplineSurfaceOffsetOptions options, CancellationToken cancellationToken)
    {
        var (u, v) = PlanOffsetGrid(distance, tolerance, options, cancellationToken);
        if (options.ConditionSampling && mode == SurfaceOffsetParameterization.Inherited)
            return FitConditionedInheritedOffset(distance, tolerance, options, u, v, cancellationToken);

        var points = ReadOffsetGridSamples(u, v, distance, cancellationToken);
        if (mode == SurfaceOffsetParameterization.Inherited)
            return SimplifyOffsetFit(InterpolateGrid(points, u, v, options.DegreeU, options.DegreeV), tolerance);

        var spacing = mode switch
        {
            SurfaceOffsetParameterization.ChordLength => SplineInterpolationParameterization.ChordLength,
            SurfaceOffsetParameterization.Centripetal => SplineInterpolationParameterization.Centripetal,
            _ => SplineInterpolationParameterization.Uniform,
        };
        var countU = Math.Min(u.Length, _knotsU.Length + 1);
        var countV = Math.Min(v.Length, _knotsV.Length + 1);
        var fitted = ApproximateGrid(points, u.Length, v.Length, countU, countV, OffsetDegree, OffsetDegree, spacing);
        return SimplifyOffsetFit(fitted, options.ConditionSampling ? tolerance * .5 : tolerance).Reparameterize(ActiveSurfaceBounds);
    }

    private Point3d[] ReadOffsetGridSamples(double[] u, double[] v, double distance, CancellationToken cancellationToken)
    {
        if ((long)u.Length * v.Length > Array.MaxLength)
            throw new ArithmeticException("The offset sample grid exceeds the supported size.");
        var points = new Point3d[u.Length * v.Length];
        for (var i = 0; i < u.Length; i++)
            for (var j = 0; j < v.Length; j++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                // NLib's NL_LEFT grid flag selects intervals closed at the lower knot.
                var point = EvaluateOffsetNormal(u[i], v[j], SplineKnotSide.Right, SplineKnotSide.Right, out var normal);
                points[i * v.Length + j] = DisplaceOffsetPoint(point, normal, distance);
            }
        return points;
    }

    private static BSplineSurface SimplifyOffsetFit(BSplineSurface fit, double tolerance) =>
        fit.DegreeU == OffsetDegree && fit.DegreeV == OffsetDegree ? fit.SimplifyBicubicFit(tolerance) :
        fit.RemoveKnots(tolerance).Surface;

    private (double[] U, double[] V) PlanOffsetGrid(double distance, double tolerance, SplineSurfaceOffsetOptions options,
        CancellationToken cancellationToken)
    {
        var rectangle = ActiveSurfaceBounds;
        var u = ReadSpans(_knotsU, DegreeU, rectangle.U);
        var v = ReadSpans(_knotsV, DegreeV, rectangle.V);
        var segmentsU = new int[u.Length];
        var segmentsV = new int[v.Length];
        var thinU = .00005 * rectangle.Width;
        var thinV = .00005 * rectangle.Height;
        var density = Math.Pow(tolerance, options.DegreeU == 1 || options.DegreeV == 1 ? -.5 : -.34);
        var degreeFloor = 2 * Math.Max(options.DegreeU, options.DegreeV);
        var scaledDistance = ScaledNumber.From(options.ConditionSampling ? Math.Abs(distance) : distance);
        var width = ScaledNumber.From(rectangle.Width);
        var height = ScaledNumber.From(rectangle.Height);
        for (var i = 0; i < u.Length; i++)
            for (var j = 0; j < v.Length; j++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var rangeU = u[i].Interval;
                var rangeV = v[j].Interval;
                var segments = 1;
                if (options.ConditionSampling)
                {
                    var bounds = SampleOffsetSecondPartials(rangeU, rangeV, 0, 0, scaledDistance, normalized: true);
                    var fractionU = ScaledNumber.From(rangeU.Length).Divide(width);
                    var fractionV = ScaledNumber.From(rangeV.Length).Divide(height);
                    segmentsU[i] = Math.Max(segmentsU[i], CountConditionedSegments(fractionU, fractionV, bounds.UU, bounds.UV));
                    segmentsV[j] = Math.Max(segmentsV[j], CountConditionedSegments(fractionV, fractionU, bounds.VV, bounds.UV));
                    continue;
                }
                if (rangeU.Length > thinU && rangeV.Length > thinV)
                {
                    var bounds = SampleOffsetSecondPartials(rangeU, rangeV, 0, 0, scaledDistance, normalized: true);
                    var model = bounds.UU.Add(bounds.VV).Multiply(ScaledNumber.From(.125))
                        .Add(bounds.UV.Multiply(ScaledNumber.From(.25))).SquareRoot().ToDouble();
                    var needed = Math.Ceiling(density * Math.Max(degreeFloor, model));
                    segments = needed >= OffsetPatchSegmentLimit
                        ? EstimateDenseOffsetSegments(rangeU, rangeV, distance, tolerance)
                        : Math.Max(1, (int)needed);
                }
                segmentsU[i] = Math.Max(segmentsU[i], segments);
                segmentsV[j] = Math.Max(segmentsV[j], segments);
            }

        var countU = segmentsU.Sum() + 1d;
        var countV = segmentsV.Sum() + 1d;
        if (countU * countV > OffsetGridTarget)
        {
            var factor = Math.Sqrt(OffsetGridTarget / (countU * countV));
            ReduceGrid(segmentsU, factor, options.ConditionSampling ? 1 : DegreeU);
            ReduceGrid(segmentsV, factor, options.ConditionSampling ? 1 : DegreeV);
        }
        EnsureSubdivisionCount(segmentsU, Math.Max(options.DegreeU, OffsetDegree));
        EnsureSubdivisionCount(segmentsV, Math.Max(options.DegreeV, OffsetDegree));
        if (options.ConditionSampling && (segmentsU.Sum() + 1d) * (segmentsV.Sum() + 1d) > OffsetGridTarget)
            throw new ArithmeticException("The offset sample budget cannot accommodate the spans and degrees.");
        return (BuildSubdivisionSites(u, segmentsU), BuildSubdivisionSites(v, segmentsV));

        int CountConditionedSegments(ScaledNumber fraction, ScaledNumber other, ScaledNumber second, ScaledNumber mixed)
        {
            var bound = second.Add(mixed.Multiply(fraction.Divide(other))).Multiply(ScaledNumber.From(.125));
            var curvature = bound.SquareRoot().Multiply(ScaledNumber.From(density)).ToDouble();
            if (!double.IsFinite(curvature))
                throw new ArithmeticException("The conditioned offset sample count is outside the finite range.");
            var floor = degreeFloor * fraction.ToDouble();
            return (int)Math.Clamp(Math.Ceiling(Math.Max(floor, curvature)), 1, OffsetPatchSegmentLimit);
        }
    }

    private int EstimateDenseOffsetSegments(ParameterInterval u, ParameterInterval v, double distance, double tolerance)
    {
        var patch = Extract(new Bounds2d(u, v));
        var controls = patch.ControlPoints.ToArray();
        var nv = patch.ControlPointCountV;
        for (var i = 0; i <= DegreeU; i++)
            for (var j = 0; j <= DegreeV; j++)
            {
                EvaluateOffsetNormal(u.Evaluate(i / (double)DegreeU), v.Evaluate(j / (double)DegreeV),
                    i == DegreeU ? SplineKnotSide.Left : SplineKnotSide.Right,
                    j == DegreeV ? SplineKnotSide.Left : SplineKnotSide.Right, out var normal);
                var index = i * nv + j;
                controls[index] = DisplaceOffsetPoint(controls[index], normal, distance);
            }
        var moved = new BSplineSurface(DegreeU, DegreeV, controls, patch.KnotsU, patch.KnotsV, patch.Weights);
        var area = moved.MeasureControlPolygons(true).Longest.Multiply(moved.MeasureControlPolygons(false).Longest);
        var intervals = area.Divide(ScaledNumber.From(tolerance)).SquareRoot().ToDouble();
        return (int)Math.Clamp(Math.Ceiling(intervals), 1, OffsetPatchSegmentLimit);
    }

    private static void ReduceGrid(Span<int> segments, double factor, int minimum)
    {
        for (var i = 0; i < segments.Length; i++)
            segments[i] = Math.Max(minimum, (int)(segments[i] * factor));
    }

    private static void EnsureSubdivisionCount(Span<int> segments, int minimum)
    {
        var total = 0L;
        foreach (var count in segments)
            total += count;
        if (total < minimum)
            segments[0] += minimum - (int)total;
    }

    private static double[] BuildSubdivisionSites(ReadOnlySpan<(ParameterInterval Interval, int Span)> spans, int[] counts)
    {
        var sites = new double[checked(counts.Sum() + 1)];
        sites[0] = spans[0].Interval.Min;
        var index = 1;
        for (var i = 0; i < spans.Length; i++)
        {
            var range = spans[i].Interval;
            var increment = range.Length / counts[i];
            for (var j = 1; j < counts[i]; j++)
            {
                var parameter = range.Min + j * increment;
                if (!(parameter > sites[index - 1] && parameter < range.Max))
                    throw new ArithmeticException("The surface sample sites cannot be separated in double precision.");
                sites[index++] = parameter;
            }
            sites[index++] = range.Max;
        }
        return sites;
    }

    private Point3d EvaluateOffsetNormal(double u, double v, SplineKnotSide sideU, SplineKnotSide sideV, out Vector3d normal)
    {
        var point = ReadScaledSurfaceTangents(u, v, sideU, sideV, out var du, out var dv);
        var cross = du.Coordinates.Cross(dv.Coordinates);
        var length = cross.Length;
        if (!length.MagnitudeWithin(ScaledNumber.From(1e-10)))
            normal = cross.Unit(length);
        else if (!TryEvaluateNormalCore(u, v, sideU, sideV, out normal))
            throw new ArithmeticException("An offset sample has no usable surface normal.");
        return point;
    }

    private static Point3d DisplaceOffsetPoint(Point3d point, Vector3d normal, double distance)
    {
        var moved = point.Along(normal, distance);
        if (!moved.IsFinite)
            throw new ArithmeticException("The displaced surface sample exceeds the finite coordinate range.");
        return moved;
    }

    private readonly record struct OffsetSecondPartials(ScaledNumber UU, ScaledNumber UV, ScaledNumber VV)
    {
        public OffsetSecondPartials Maximum(OffsetSecondPartials other) =>
            new(Max(UU, other.UU), Max(UV, other.UV), Max(VV, other.VV));

        private static ScaledNumber Max(ScaledNumber first, ScaledNumber second) =>
            second.Significand > 0 && !second.MagnitudeWithin(first) ? second : first;
    }
}
