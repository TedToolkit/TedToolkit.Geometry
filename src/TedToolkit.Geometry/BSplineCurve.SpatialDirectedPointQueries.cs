// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// Adapts the spatial directed minimum and ray-fire point operations in SmCurve.cpp, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>The longitudinal objective for a spatial curve and line.</summary>
public enum SpatialDirectedPointQuery
{
    /// <summary>Finds the smallest signed distance among qualifying approaches to the supporting line.</summary>
    SignedMinimum,

    /// <summary>Finds the first qualifying approach at or ahead of the ray origin.</summary>
    Ray,
}

/// <summary>Controls a spatial directed point query.</summary>
/// <param name="Query">The signed minimum or forward ray objective.</param>
/// <param name="DistanceTolerance">The nonnegative tolerance for transverse separation and equivalent longitudinal distances.</param>
/// <param name="SingleResult">Whether to keep one best result, with source parameter order breaking exact ties.</param>
/// <param name="MaximumDistance">An optional upper bound on signed distance, nonnegative for a ray.</param>
public readonly record struct SpatialDirectedPointSearchOptions(SpatialDirectedPointQuery Query = SpatialDirectedPointQuery.SignedMinimum,
    double DistanceTolerance = 0, bool SingleResult = false, double? MaximumDistance = null);

public sealed partial class BSplineCurve
{
    /// <summary>Finds the earliest qualifying approach to a spatial line or ray.</summary>
    /// <param name="origin">The finite point at zero longitudinal distance.</param>
    /// <param name="direction">A finite nonzero direction. Distances use its normalized direction.</param>
    /// <param name="options">The objective, distance tolerance, selection, and optional upper bound.</param>
    /// <param name="interval">A closed subinterval of the active spline domain, or null for the full domain.</param>
    /// <returns>Qualifying solutions in increasing source-parameter order, with original spatial points.</returns>
    /// <remarks>
    /// An isolated hit is a local minimum of perpendicular distance to the supporting line, including
    /// an eligible endpoint. A ray keeps only nonnegative longitudinal distances. A constant-distance
    /// span contributes its longitudinal extrema and, for a ray, any crossing at zero longitudinal distance.
    /// A span with constant longitudinal and perpendicular distances can return a range.
    /// </remarks>
    /// <exception cref="ArgumentException">The origin or direction is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The interval or search options are invalid.</exception>
    /// <exception cref="ArithmeticException">The spatial geometry cannot be evaluated at the available precision.</exception>
    public DirectedPointSolution[] SolveSpatialDirectedPoint(Point3d origin, Vector3d direction,
        SpatialDirectedPointSearchOptions options = default, ParameterInterval? interval = null) =>
        SolveSpatialDirectedPoint(origin, direction, options, interval, topologyRay: false, reverseTraversal: false);

    internal DirectedPointSolution[] SolveTopologyRay(Point3d origin, Vector3d direction,
        SpatialDirectedPointSearchOptions options, bool reverseTraversal) =>
        SolveSpatialDirectedPoint(origin, direction, options, interval: null, topologyRay: true, reverseTraversal);

    private DirectedPointSolution[] SolveSpatialDirectedPoint(Point3d origin, Vector3d direction,
        SpatialDirectedPointSearchOptions options, ParameterInterval? interval, bool topologyRay, bool reverseTraversal)
    {
        var (domain, transverse) = ValidateSpatialPointSearch(origin, direction, options, interval);
        var candidates = new List<DirectedPointSolution>();
        if (domain.Length == 0 && HasPointQueryBreak(domain.Min))
        {
            AddSpatialApproach(domain.Min, SplineKnotSide.Left, transverse, options, candidates);
            AddSpatialApproach(domain.Min, SplineKnotSide.Right, transverse, options, candidates);
        }
        else
        {
            var approaches = SolvePointInSpans(transverse, new(CurvePointQuery.Intersect, options.DistanceTolerance), domain);
            foreach (var approach in approaches)
            {
                if (approach.IsRange)
                    CollectSpatialRange(approach.Parameters, transverse, options, candidates, topologyRay, reverseTraversal);
                else
                    AddSpatialApproach(approach.Parameters.Min, approach.Side, transverse, options, candidates);
            }
        }
        return SelectDirectedPoints(candidates, new(DirectedPointQuery.SignedMinimum, options.DistanceTolerance, options.SingleResult));
    }

    private (ParameterInterval Domain, PointQueryMetric Transverse) ValidateSpatialPointSearch(Point3d origin, Vector3d direction,
        SpatialDirectedPointSearchOptions options, ParameterInterval? interval)
    {
        if (!Enum.IsDefined(options.Query) || !(options.DistanceTolerance >= 0 && double.IsFinite(options.DistanceTolerance)) ||
            options.MaximumDistance is { } upper && (!double.IsFinite(upper) ||
                (upper < 0 && options.Query == SpatialDirectedPointQuery.Ray)))
            throw new ArgumentOutOfRangeException(nameof(options));

        var domain = AnalyticCurvePointQueries.ValidateSearch(this, origin, default, interval);
        if (!direction.TryNormalizeDirection(out var unit))
            throw new ArgumentException("A finite nonzero direction is required.", nameof(direction));
        return (domain, new PointQueryMetric(origin, unit));
    }

    private void CollectSpatialRange(ParameterInterval range, PointQueryMetric transverse, SpatialDirectedPointSearchOptions options,
        List<DirectedPointSolution> candidates, bool topologyRay, bool reverseTraversal)
    {
        var source = RefinePointQuerySpans(range);
        var axis = transverse.Normal;
        var spatial = new PointQueryMetric(transverse.Target);
        for (var i = Degree; i < source._controlPoints.Length; i++)
        {
            var min = source._knots[i];
            var max = source._knots[i + 1];
            if (min == max)
                continue;
            var first = i - Degree;
            var points = source._controlPoints.AsSpan(first, Degree + 1);
            if (topologyRay && IsCoincidentWithRay(points, transverse))
            {
                CollectCoincidentRaySpan(new(min, max), transverse, options, candidates, reverseTraversal);
                continue;
            }
            ReadOnlySpan<double> weights = source._weights.Length == 0 ? [] : source._weights.AsSpan(first, Degree + 1);
            var scaledWeights = ScaleDirectedWeights(weights, points.Length);
            var relative = DirectedControlOffsets(points, spatial, relativeToTarget: false);
            var along = DirectedCoordinatePolynomial(relative, scaledWeights, axis, out var zero);
            if (MaximumControlMagnitude(along) <= zero)
            {
                AddSpatialApproach(min, SplineKnotSide.Right, transverse, options, candidates, rangeEnd: max);
                continue;
            }

            var parameters = DirectedStationaryParameters(min, max, along, scaledWeights, weights.IsEmpty);
            var originRoots = new HashSet<double>();
            if (options.Query == SpatialDirectedPointQuery.Ray)
            {
                var offsets = DirectedControlOffsets(points, spatial, relativeToTarget: true);
                var coordinates = DirectedCoordinatePolynomial(offsets, scaledWeights, axis, out var zeroDistance);
                if (Math.Abs(coordinates[0]) <= zeroDistance)
                    originRoots.Add(min);
                if (Math.Abs(coordinates[^1]) <= zeroDistance)
                    originRoots.Add(max);
                foreach (var fraction in IsolateBernsteinRoots(coordinates, zeroDistance))
                    originRoots.Add(min + fraction * (max - min));
                parameters.UnionWith(originRoots);
            }
            foreach (var parameter in parameters)
                AddSpatialApproach(parameter, parameter == max ? SplineKnotSide.Left : SplineKnotSide.Right,
                    transverse, options, candidates, axialRoot: originRoots.Contains(parameter));
        }
    }

    private static bool IsCoincidentWithRay(ReadOnlySpan<Point3d> points, PointQueryMetric ray)
    {
        foreach (var point in points)
        {
            var offset = point.OffsetFrom(ray.Target);
            if (!offset.IsFinite || !(offset.Cross(ray.Normal).Length <= 1e-12 * (1 + offset.MaximumMagnitude)))
                return false;
        }
        return true;
    }

    private void CollectCoincidentRaySpan(ParameterInterval span, PointQueryMetric ray,
        SpatialDirectedPointSearchOptions options, List<DirectedPointSolution> candidates, bool reverseTraversal)
    {
        var start = Evaluate(span.Min, SplineKnotSide.Right);
        var end = Evaluate(span.Max, SplineKnotSide.Left);
        var chord = end.OffsetFrom(start);
        if (!chord.TryNormalizeDirection(out var tangent))
            return;
        var fraction = Math.Clamp(ray.Target.OffsetFrom(start).Dot(tangent) / chord.Length, 0, 1);
        var samples = new List<DirectedPointSolution>(4);
        ReadOnlySpan<double> otherFractions = [.5, 0, 1];
        foreach (var other in otherFractions)
        {
            if (Math.Abs(fraction - other) <= 1e-6)
                continue;
            if (Sample(other) is { } sample)
                samples.Add(sample);
        }
        samples.Sort((first, second) => first.SignedDistance.CompareTo(second.SignedDistance));
        if (Sample(fraction) is { } seed)
        {
            // SmCPGlobalSolver inserts the unchanged chord seed by source parameter,
            // then bounds the retained list using the first entry's ray distance.
            var index = samples.FindIndex(sample => reverseTraversal
                ? sample.Parameters.Min < seed.Parameters.Min : sample.Parameters.Min > seed.Parameters.Min);
            samples.Insert(index < 0 ? samples.Count : index, seed);
        }
        while (samples.Count > 1 && Math.Abs(samples[^1].SignedDistance - samples[0].SignedDistance) > options.DistanceTolerance)
            samples.RemoveAt(samples.Count - 1);
        candidates.AddRange(samples);

        DirectedPointSolution? Sample(double at) => SampleSpatialApproach(span.Evaluate(at),
            at == 1 ? SplineKnotSide.Left : SplineKnotSide.Right, ray, options);
    }

    private void AddSpatialApproach(double parameter, SplineKnotSide side, PointQueryMetric transverse,
        SpatialDirectedPointSearchOptions options, List<DirectedPointSolution> candidates, double? rangeEnd = null, bool axialRoot = false)
    {
        if (SampleSpatialApproach(parameter, side, transverse, options, rangeEnd, axialRoot) is { } result)
            AppendDirectedCandidate(result, candidates);
    }

    private DirectedPointSolution? SampleSpatialApproach(double parameter, SplineKnotSide side, PointQueryMetric transverse,
        SpatialDirectedPointSearchOptions options, double? rangeEnd = null, bool axialRoot = false)
    {
        var point = Evaluate(parameter, side);
        var residual = transverse.Offset(point).Length;
        if (!double.IsFinite(residual))
            throw new ArithmeticException("The distance to the supporting line exceeds the finite range.");
        if (residual > options.DistanceTolerance)
            return null;

        var gap = point.OffsetFrom(transverse.Target);
        var scale = gap.MaximumMagnitude;
        var normalized = scale == 0 ? default : gap.Divide(scale);
        var (along, bound) = DistanceSlopeTerm(normalized, transverse.Normal);
        var distance = along * scale;
        if (!double.IsFinite(distance))
            throw new ArithmeticException("The longitudinal distance exceeds the finite range.");
        if (options.Query == SpatialDirectedPointQuery.Ray)
        {
            if (axialRoot || Math.Abs(along) <= 16 * PointQueryRoundoff * bound)
                distance = 0;
            else if (distance < 0)
                return null;
        }
        if (options.MaximumDistance is { } upper && distance - upper > options.DistanceTolerance)
            return null;
        return new(new(parameter, rangeEnd ?? parameter), point, distance, residual, side);
    }
}
