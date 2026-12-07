// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts the scalar curve-point operations in SmCurve.cpp, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    private const double PointQueryRoundoff = 2.220446049250313e-16;

    /// <summary>Finds the closest or farthest points after orthogonally projecting the curve and target to a plane.</summary>
    /// <param name="point">The finite target in world coordinates.</param>
    /// <param name="projection">A parallel projection with a finite origin and a finite nonzero normal.</param>
    /// <param name="options">The closest or farthest query, distance tolerance, selection, and optional bound.</param>
    /// <param name="interval">A closed subinterval of the active spline domain, or null for the whole domain.</param>
    /// <returns>The original parameters and spatial positions with projected distances, ordered by parameter.</returns>
    /// <remarks>
    /// The normal is normalized before use. Distance depends on its direction and is independent of the plane origin.
    /// Equidistant spans can return ranges, including a span whose projection is a point.
    /// </remarks>
    /// <exception cref="ArgumentException">The target or projection is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The interval or search options are invalid.</exception>
    /// <exception cref="ArithmeticException">The projected geometry cannot be evaluated at the available precision.</exception>
    public CurvePointSolution[] SolveProjectedPoint(Point3d point, PlaneProjection3d projection,
        CurvePointSearchOptions options = default, ParameterInterval? interval = null)
    {
        var domain = AnalyticCurvePointQueries.ValidateSearch(this, point, options, interval);
        if (options.Query is not (CurvePointQuery.Closest or CurvePointQuery.Farthest))
            throw new ArgumentOutOfRangeException(nameof(options), "Projected point queries support closest and farthest.");
        return SolvePointInSpans(new PointQueryMetric(point, GetPointQueryNormal(projection)), options, domain);
    }

    internal static Vector3d GetPointQueryNormal(PlaneProjection3d projection)
    {
        if (projection.Kind != PlaneProjection3d.ProjectionKind.Parallel || !projection.Origin.IsFinite ||
            !projection.Axis.TryNormalizeDirection(out var normal))
            throw new ArgumentException("A finite orthogonal projection plane is required.", nameof(projection));
        return normal;
    }

    internal CurvePointSolution[] SolvePointInSpans(Point3d target, CurvePointSearchOptions options, ParameterInterval domain) =>
        SolvePointInSpans(new PointQueryMetric(target), options, domain);

    private CurvePointSolution[] SolvePointInSpans(PointQueryMetric metric, CurvePointSearchOptions options, ParameterInterval domain)
    {
        var candidates = new List<CurvePointSolution>();
        if (domain.Length == 0)
        {
            var parameter = domain.Min;
            var side = parameter == DomainEnd ? SplineKnotSide.Left : SplineKnotSide.Right;
            var solution = SamplePointQuery(metric, parameter, side);
            if (options.Query == CurvePointQuery.Normal)
            {
                var (_, tangent) = EvaluateWithDerivative(parameter, side);
                var gap = metric.Offset(solution.Point);
                if (gap.TryNormalizeDirection(out var direction) && tangent.TryNormalizeDirection(out var unit) &&
                    Math.Abs(direction.Dot(unit)) > 16 * PointQueryRoundoff)
                    return [];
            }
            return AnalyticCurvePointQueries.MeetsDistanceLimit(solution.Distance, options) ? [solution] : [];
        }

        var source = RefinePointQuerySpans(domain);
        PointQuerySpan? previous = null;
        for (var i = Degree; i < source._controlPoints.Length; i++)
        {
            var min = source._knots[i];
            var max = source._knots[i + 1];
            if (min == max)
                continue;
            var startControl = i - Degree;
            var controls = source._controlPoints.AsSpan(startControl, Degree + 1);
            ReadOnlySpan<double> weights = source._weights.Length == 0 ? [] :
                source._weights.AsSpan(startControl, Degree + 1);
            var span = AnalyzePointQuerySpan(min, max, controls, weights, metric);
            var fullKnot = source._knots[startControl] == min;
            AppendPointQueryJoin(previous, span, fullKnot, metric, options, candidates);
            AppendPointQueryInterior(span, metric, options, candidates);
            previous = span;
        }
        AppendPointQueryJoin(previous, null, false, metric, options, candidates);
        return AnalyticCurvePointQueries.SelectResults(candidates, options);
    }

    internal BSplineCurve RefinePointQuerySpans(ParameterInterval domain)
    {
        var clipped = domain.Min == DomainStart && domain.Max == DomainEnd && IsClamped ? this : Extract(domain);
        var insertions = new List<double>();
        for (var i = Degree + 1; i < clipped._controlPoints.Length;)
        {
            var next = i + 1;
            while (next < clipped._controlPoints.Length && clipped._knots[next] == clipped._knots[i])
                next++;
            for (var multiplicity = next - i; multiplicity < Degree; multiplicity++)
                insertions.Add(clipped._knots[i]);
            i = next;
        }
        return insertions.Count == 0 ? clipped : clipped.InsertSortedKnots(
            System.Runtime.InteropServices.CollectionsMarshal.AsSpan(insertions), nameof(domain));
    }

    private void AppendPointQueryJoin(PointQuerySpan? previous, PointQuerySpan? next, bool fullKnot,
        PointQueryMetric metric, CurvePointSearchOptions options, List<CurvePointSolution> candidates)
    {
        var parameter = previous?.Max ?? next!.Min;
        var separate = fullKnot && previous is not null && next is not null && HasPointQueryBreak(parameter);
        if (separate)
        {
            AppendPointQueryJoin(previous, null, false, metric, options, candidates);
            AppendPointQueryJoin(null, next, false, metric, options, candidates);
            return;
        }

        var side = next is null ? SplineKnotSide.Left : SplineKnotSide.Right;
        if (options.Query == CurvePointQuery.Normal)
        {
            if (previous is { IsFlat: true } || next is { IsFlat: true })
                return;
            if (next is { StartStationary: true })
                AddPointQueryCandidate(SamplePointQuery(metric, parameter, side), candidates);
            else if (previous is { EndStationary: true })
                AddPointQueryCandidate(SamplePointQuery(metric, parameter, SplineKnotSide.Left), candidates);
            return;
        }
        if (options.Query == CurvePointQuery.AtDistance)
        {
            // Endpoints are handled alongside the corresponding monotone interval to avoid near-root duplicates.
            return;
        }
        if ((previous is { IsFlat: true } || next is { IsFlat: true }) ||
            !IsPointQueryExtremum(previous?.Slopes[^1] ?? 0, next?.Slopes[0] ?? 0, options.Query))
            return;
        AddPointQueryCandidate(SamplePointQuery(metric, parameter, side), candidates, options);
    }

    private void AppendPointQueryInterior(PointQuerySpan span, PointQueryMetric metric, CurvePointSearchOptions options,
        List<CurvePointSolution> candidates)
    {
        if (span.IsFlat)
        {
            var start = SamplePointQuery(metric, span.Min, SplineKnotSide.Right);
            AddPointQueryCandidate(start with { Parameters = new(span.Min, span.Max) }, candidates, options);
            return;
        }
        if (options.Query == CurvePointQuery.AtDistance)
        {
            AppendDistanceCrossings(span, metric, options, candidates);
            return;
        }
        for (var i = 0; i < span.Roots.Length; i++)
        {
            if (options.Query == CurvePointQuery.Normal || IsPointQueryExtremum(span.Slopes[i], span.Slopes[i + 1], options.Query))
                AddPointQueryCandidate(SamplePointQuery(metric, span.Roots[i], SplineKnotSide.Right), candidates, options);
        }
    }

    private void AppendDistanceCrossings(PointQuerySpan span, PointQueryMetric metric, CurvePointSearchOptions options,
        List<CurvePointSolution> candidates)
    {
        var left = SamplePointQuery(metric, span.Min, SplineKnotSide.Right);
        var leftError = left.Distance - options.TargetDistance;
        var leftHasCrossing = false;
        for (var i = 0; i <= span.Roots.Length; i++)
        {
            var final = i == span.Roots.Length;
            var right = SamplePointQuery(metric, final ? span.Max : span.Roots[i],
                final ? SplineKnotSide.Left : SplineKnotSide.Right);
            var rightError = right.Distance - options.TargetDistance;
            var crossing = leftError != 0 && rightError != 0 && Math.Sign(leftError) != Math.Sign(rightError);
            if (!leftHasCrossing && !crossing)
                AddPointQueryCandidate(left, candidates, options);
            if (crossing)
            {
                var solution = RefinePointQueryDistance(metric, options.TargetDistance, left, right);
                AddPointQueryCandidate(solution, candidates, options);
            }
            left = right;
            leftError = rightError;
            leftHasCrossing = crossing;
        }
        if (!leftHasCrossing)
            AddPointQueryCandidate(left, candidates, options);
    }

    private CurvePointSolution RefinePointQueryDistance(PointQueryMetric metric, double distance,
        CurvePointSolution left, CurvePointSolution right)
    {
        while (true)
        {
            var low = left.Parameters.Min;
            var high = right.Parameters.Min;
            var parameter = low + (high - low) * .5;
            if (parameter <= low || parameter >= high)
                return Math.Abs(left.Distance - distance) <= Math.Abs(right.Distance - distance) ? left : right;
            var middle = SamplePointQuery(metric, parameter, SplineKnotSide.Right);
            if (middle.Distance == distance)
                return middle;
            if ((left.Distance < distance) == (middle.Distance < distance))
                left = middle;
            else
                right = middle;
        }
    }

    private CurvePointSolution SamplePointQuery(PointQueryMetric metric, double parameter, SplineKnotSide side)
    {
        var point = Evaluate(parameter, side);
        var distance = metric.Offset(point).Length;
        if (!double.IsFinite(distance))
            throw new ArithmeticException("The curve-point distance exceeds the finite range.");
        return new CurvePointSolution(new(parameter), point, distance) { Side = side };
    }

    private void AddPointQueryCandidate(CurvePointSolution candidate, List<CurvePointSolution> candidates,
        CurvePointSearchOptions? options = null)
    {
        if (options is { } filter && !AnalyticCurvePointQueries.MeetsDistanceLimit(candidate.Distance, filter))
            return;
        if (candidates.Count > 0)
        {
            var last = candidates[^1];
            var join = candidate.Parameters.Min;
            if (last.Parameters.Max == join && !HasPointQueryBreak(join))
            {
                if (!last.IsRange && !candidate.IsRange)
                {
                    if (candidate.Side == SplineKnotSide.Right)
                        candidates[^1] = candidate;
                    return;
                }
                if (!last.IsRange || !candidate.IsRange || Math.Abs(last.Distance - candidate.Distance) <=
                    32 * PointQueryRoundoff * Math.Max(last.Distance, candidate.Distance))
                {
                    // A continuous join shares its endpoint. Preserve the first point and side over merged spans.
                    candidates[^1] = last with { Parameters = new(last.Parameters.Min, candidate.Parameters.Max) };
                    return;
                }
            }
        }
        candidates.Add(candidate);
    }

    internal bool HasPointQueryBreak(double parameter)
    {
        if (parameter <= DomainStart || parameter >= DomainEnd)
            return false;
        var firstControl = SplineBasis.FindSpan(_knots, Degree, parameter) - Degree;
        return _knots[firstControl] == parameter && _controlPoints[firstControl - 1] != _controlPoints[firstControl];
    }

    private static bool IsPointQueryExtremum(int before, int after, CurvePointQuery query) =>
        query == CurvePointQuery.Farthest ? before >= 0 && after <= 0 : before <= 0 && after >= 0;

    internal readonly record struct PointQueryMetric(Point3d Target, Vector3d Normal = default)
    {
        public Vector3d Offset(Point3d point) => Between(point, Target);

        public Vector3d Between(Point3d first, Point3d second)
        {
            var difference = first.OffsetFrom(second);
            if (Normal == default || !difference.IsFinite)
                return difference;

            // Keep the low bits of the displacement when a large depth difference dominates a coordinate.
            var remainder = new Vector3d(SubtractionRemainder(first.X, second.X, difference.X),
                SubtractionRemainder(first.Y, second.Y, difference.Y),
                SubtractionRemainder(first.Z, second.Z, difference.Z));
            return Measure(difference).Add(Measure(remainder));
        }

        // Crossing with a unit normal rotates in-plane vectors by a quarter turn and removes the axial component.
        public Vector3d Measure(Vector3d vector) =>
            new(
                Difference(vector.Y * Normal.Z, vector.Z * Normal.Y),
                Difference(vector.Z * Normal.X, vector.X * Normal.Z),
                Difference(vector.X * Normal.Y, vector.Y * Normal.X));

        private static double SubtractionRemainder(double first, double second, double difference)
        {
            var roundedSecond = first - difference;
            var roundedFirst = difference + roundedSecond;
            return (first - roundedFirst) + (roundedSecond - second);
        }

        private static double Difference(double first, double second)
        {
            var difference = first - second;
            // Preserve a cancellation at product roundoff as zero, including oblique axial spans.
            return Math.Abs(difference) <= 4 * PointQueryRoundoff * Math.Max(Math.Abs(first), Math.Abs(second))
                ? 0 : difference;
        }
    }

    private sealed record PointQuerySpan(double Min, double Max, double[] Roots, int[] Slopes,
        bool StartStationary, bool EndStationary)
    {
        public bool IsFlat => Slopes.Length == 0;
    }
}
