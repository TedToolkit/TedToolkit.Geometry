// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// Adapts the planar directed curve-point operations in SmCurve.cpp, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>The objective on the projected line through a target.</summary>
public enum DirectedPointQuery
{
    /// <summary>Minimizes the absolute distance along the line.</summary>
    Closest,

    /// <summary>Maximizes the absolute distance along the line.</summary>
    Farthest,

    /// <summary>Minimizes signed distance, with negative values behind the target.</summary>
    SignedMinimum,
}

/// <summary>Controls a planar directed point query.</summary>
/// <param name="Query">The distance objective.</param>
/// <param name="DistanceTolerance">The nonnegative tolerance for residuals, equivalent distances, and bounds.</param>
/// <param name="SingleResult">Whether to keep the best result, using parameter order to break exact ties.</param>
/// <param name="DistanceLimit">An optional upper bound for a minimum or a lower bound for a maximum, in model units.</param>
public readonly record struct DirectedPointSearchOptions(DirectedPointQuery Query = DirectedPointQuery.Closest,
    double DistanceTolerance = 0, bool SingleResult = false, double? DistanceLimit = null);

/// <summary>A bounded directed curve solution, measured in space or in a projection plane.</summary>
/// <param name="Parameters">The source parameter interval, with equal ends for a point.</param>
/// <param name="Point">The original spatial point at the start of the interval.</param>
/// <param name="SignedDistance">The distance along the query direction. Positive values are ahead of the target.</param>
/// <param name="TransverseResidual">The perpendicular distance to the query line in the chosen metric.</param>
/// <param name="Side">The evaluation side at the start of the interval.</param>
public readonly record struct DirectedPointSolution(ParameterInterval Parameters, Point3d Point,
    double SignedDistance, double TransverseResidual, SplineKnotSide Side)
{
    /// <summary>The nonnegative distance along the query line.</summary>
    public double Distance => Math.Abs(SignedDistance);

    /// <summary>Whether the solution covers an interval at constant distance.</summary>
    public bool IsRange => Parameters.Length > 0;
}

public sealed partial class BSplineCurve
{
    /// <summary>Finds distance extrema on the line through the projected target along the projected direction.</summary>
    /// <param name="point">The finite target point in world space.</param>
    /// <param name="projection">An orthogonal projection plane.</param>
    /// <param name="direction">A finite direction with a nonzero component in the plane. That component is normalized.</param>
    /// <param name="options">The distance objective, tolerance, selection, and optional limit.</param>
    /// <param name="interval">A closed subinterval of the active spline domain, or null for the full domain.</param>
    /// <returns>Solutions in increasing parameter order, preserving distinct spatial limits at a knot.</returns>
    /// <remarks>
    /// The query line extends both ways from the target. A coincident span with varying distance contributes
    /// endpoints, longitudinal extrema, and target crossings as applicable. Constant-distance spans can return ranges.
    /// </remarks>
    /// <exception cref="ArgumentException">The target, projection plane, or direction is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The interval or search options are invalid.</exception>
    /// <exception cref="ArithmeticException">The geometry cannot be evaluated at the available precision.</exception>
    public DirectedPointSolution[] SolveDirectedPoint(Point3d point, PlaneProjection3d projection, Vector3d direction,
        DirectedPointSearchOptions options = default, ParameterInterval? interval = null)
    {
        if (!Enum.IsDefined(options.Query) || !(options.DistanceTolerance >= 0 && double.IsFinite(options.DistanceTolerance)) ||
            options.DistanceLimit is { } limit && (!double.IsFinite(limit) || (limit < 0 && options.Query != DirectedPointQuery.SignedMinimum)))
            throw new ArgumentOutOfRangeException(nameof(options));

        var domain = AnalyticCurvePointQueries.ValidateSearch(this, point, default, interval);
        var metric = new PointQueryMetric(point, GetPointQueryNormal(projection));
        // The two axes are expressed in the rotated projection coordinates used by the metric.
        if (!direction.TryNormalizeDirection(out var unit) || !metric.Measure(unit).TryNormalizeDirection(out var along) ||
            !metric.Normal.Cross(along).TryNormalizeDirection(out var transverse))
            throw new ArgumentException("The direction must have a finite nonzero projection in the plane.", nameof(direction));
        var frame = new DirectedQueryFrame(metric, along, transverse);
        var candidates = new List<DirectedPointSolution>();
        if (domain.Length == 0)
        {
            if (domain.Min > DomainStart)
                AddDirectedPoint(domain.Min, SplineKnotSide.Left, frame, options, candidates);
            if (domain.Max < DomainEnd)
                AddDirectedPoint(domain.Max, SplineKnotSide.Right, frame, options, candidates);
        }
        else
        {
            var source = RefinePointQuerySpans(domain);
            for (var i = Degree; i < source._controlPoints.Length; i++)
            {
                var min = source._knots[i];
                var max = source._knots[i + 1];
                if (min == max)
                    continue;
                var first = i - Degree;
                var points = source._controlPoints.AsSpan(first, Degree + 1);
                ReadOnlySpan<double> weights = source._weights.Length == 0 ? [] : source._weights.AsSpan(first, Degree + 1);
                CollectDirectedSpan(min, max, points, weights, frame, options, candidates);
            }
        }
        return SelectDirectedPoints(candidates, options);
    }

    private void CollectDirectedSpan(double min, double max, ReadOnlySpan<Point3d> points, ReadOnlySpan<double> weights,
        DirectedQueryFrame frame, DirectedPointSearchOptions options, List<DirectedPointSolution> candidates)
    {
        var offsets = DirectedControlOffsets(points, frame.Metric, relativeToTarget: true);
        var scaledWeights = ScaleDirectedWeights(weights, points.Length);
        var constraint = DirectedCoordinatePolynomial(offsets, scaledWeights, frame.Transverse, out var zero);
        if (MaximumControlMagnitude(constraint) <= zero)
        {
            CollectCoincidentDirectedSpan(min, max, points, offsets, scaledWeights, weights.IsEmpty, frame, options, candidates);
            return;
        }

        if (Math.Abs(constraint[0]) <= zero)
            AddDirectedPoint(min, SplineKnotSide.Right, frame, options, candidates);
        var previous = min;
        foreach (var fraction in IsolateBernsteinRoots(constraint, zero))
        {
            var parameter = min + fraction * (max - min);
            if (previous < parameter && parameter < max)
            {
                AddDirectedPoint(parameter, SplineKnotSide.Right, frame, options, candidates);
                previous = parameter;
            }
        }
        if (Math.Abs(constraint[^1]) <= zero)
            AddDirectedPoint(max, SplineKnotSide.Left, frame, options, candidates);
    }

    private void CollectCoincidentDirectedSpan(double min, double max, ReadOnlySpan<Point3d> points, ReadOnlySpan<Vector3d> offsets,
        ReadOnlySpan<double> weights, bool polynomial, DirectedQueryFrame frame, DirectedPointSearchOptions options,
        List<DirectedPointSolution> candidates)
    {
        // Centre the longitudinal coordinate before differentiating its homogeneous form.
        var relative = DirectedControlOffsets(points, frame.Metric, relativeToTarget: false);
        var along = DirectedCoordinatePolynomial(relative, weights, frame.Along, out var zero);
        if (MaximumControlMagnitude(along) <= zero)
        {
            AddDirectedPoint(min, SplineKnotSide.Right, frame, options, candidates, rangeEnd: max);
            return;
        }

        var parameters = DirectedStationaryParameters(min, max, along, weights, polynomial);
        if (options.Query == DirectedPointQuery.Closest)
        {
            var coordinate = DirectedCoordinatePolynomial(offsets, weights, frame.Along, out var distanceZero);
            if (MaximumControlMagnitude(coordinate) > distanceZero)
            {
                foreach (var fraction in IsolateBernsteinRoots(coordinate, distanceZero))
                    parameters.Add(min + fraction * (max - min));
            }
        }
        foreach (var parameter in parameters)
            AddDirectedPoint(parameter, parameter == max ? SplineKnotSide.Left : SplineKnotSide.Right, frame, options, candidates);
    }

    private static double[] ScaleDirectedWeights(ReadOnlySpan<double> weights, int count)
    {
        var scaled = new double[count];
        if (weights.IsEmpty)
        {
            Array.Fill(scaled, 1);
            return scaled;
        }
        var scale = 0d;
        foreach (var weight in weights)
            scale = Math.Max(weight, scale);
        for (var i = 0; i < count; i++)
        {
            scaled[i] = weights[i] / scale;
            if (scaled[i] == 0)
                throw new ArithmeticException("The directed-query weights cannot share a finite scale.");
        }
        return scaled;
    }

    // The coordinate coefficients are homogeneous when the span is rational.
    internal static SortedSet<double> DirectedStationaryParameters(double min, double max,
        ReadOnlySpan<double> along, ReadOnlySpan<double> weights, bool polynomial)
    {
        var controls = new Vector3d[along.Length];
        var difference = new Vector3d[along.Length - 1];
        for (var i = 0; i < controls.Length; i++)
            controls[i] = new(along[i], 0, 0);
        for (var i = 0; i < difference.Length; i++)
            difference[i] = controls[i + 1].Subtract(controls[i]);
        var velocity = polynomial ? difference : RationalVelocity(controls, weights, difference, new double[controls.Length]);
        var derivative = Array.ConvertAll(velocity, value => value.X);
        var fractions = IsolateBernsteinRoots(derivative, 16 * PointQueryRoundoff * MaximumControlMagnitude(along));
        var parameters = new SortedSet<double> { min, max };
        foreach (var fraction in fractions)
            parameters.Add(min + fraction * (max - min));
        return parameters;
    }

    private static Vector3d[] DirectedControlOffsets(ReadOnlySpan<Point3d> points, PointQueryMetric metric, bool relativeToTarget)
    {
        var offsets = new Vector3d[points.Length];
        var scale = 0d;
        for (var i = 0; i < points.Length; i++)
        {
            var offset = relativeToTarget ? metric.Offset(points[i]) : metric.Between(points[i], points[0]);
            if (!offset.IsFinite)
                throw new ArithmeticException("The projected control displacements must be finite.");
            offsets[i] = offset;
            scale = Math.Max(scale, offset.MaximumMagnitude);
        }
        if (scale != 0)
        {
            for (var i = 0; i < offsets.Length; i++)
                offsets[i] = offsets[i].Divide(scale);
        }
        return offsets;
    }

    private static double[] DirectedCoordinatePolynomial(ReadOnlySpan<Vector3d> offsets, ReadOnlySpan<double> weights,
        Vector3d axis, out double zero)
    {
        var result = new double[offsets.Length];
        var cancellationScale = 0d;
        for (var i = 0; i < offsets.Length; i++)
        {
            var (value, absoluteTerms) = DistanceSlopeTerm(offsets[i], axis);
            result[i] = value * weights[i];
            cancellationScale = Math.Max(cancellationScale, absoluteTerms * weights[i]);
        }
        zero = 16 * PointQueryRoundoff * cancellationScale;
        return result;
    }

    private static double MaximumControlMagnitude(ReadOnlySpan<double> values)
    {
        var result = 0d;
        foreach (var value in values)
            result = Math.Max(result, Math.Abs(value));
        return result;
    }

    private void AddDirectedPoint(double parameter, SplineKnotSide side, DirectedQueryFrame frame, DirectedPointSearchOptions options,
        List<DirectedPointSolution> candidates, double? rangeEnd = null)
    {
        var point = Evaluate(parameter, side);
        var gap = frame.Metric.Offset(point);
        var scale = gap.MaximumMagnitude;
        var normalized = scale == 0 ? default : gap.Divide(scale);
        var longitudinal = normalized.Dot(frame.Along) * scale;
        var residual = Math.Abs(normalized.Dot(frame.Transverse)) * scale;
        if (!double.IsFinite(longitudinal) || !double.IsFinite(residual))
            throw new ArithmeticException("The directed distance exceeds the finite range.");
        if (residual > options.DistanceTolerance + 32 * PointQueryRoundoff * scale)
            return;

        var result = new DirectedPointSolution(new(parameter, rangeEnd ?? parameter), point, longitudinal, residual, side);
        var value = DirectedObjective(result, options.Query);
        if (options.DistanceLimit is { } limit && value - DirectedLimit(limit, options.Query) > options.DistanceTolerance)
            return;
        AppendDirectedCandidate(result, candidates);
    }

    private void AppendDirectedCandidate(DirectedPointSolution result, List<DirectedPointSolution> candidates)
    {
        if (candidates.Count > 0)
        {
            var previous = candidates[^1];
            var parameter = result.Parameters.Min;
            if (previous.Parameters.Max == parameter && !HasPointQueryBreak(parameter) &&
                (!previous.IsRange || !result.IsRange || Math.Abs(previous.SignedDistance - result.SignedDistance) <=
                    32 * PointQueryRoundoff * Math.Max(previous.Distance, result.Distance)))
            {
                if (previous.IsRange)
                    candidates[^1] = previous with { Parameters = new(previous.Parameters.Min, result.Parameters.Max) };
                else if (result.IsRange || result.Side == SplineKnotSide.Right)
                    candidates[^1] = result;
                return;
            }
        }
        candidates.Add(result);
    }

    private static DirectedPointSolution[] SelectDirectedPoints(List<DirectedPointSolution> candidates, DirectedPointSearchOptions options)
    {
        if (candidates.Count <= 1)
            return [.. candidates];
        var best = candidates.MinBy(candidate => DirectedObjective(candidate, options.Query));
        if (options.SingleResult)
            return [best];
        var optimum = DirectedObjective(best, options.Query);
        var band = options.DistanceTolerance + 8 * PointQueryRoundoff * Math.Abs(optimum);
        return candidates.Where(candidate => DirectedObjective(candidate, options.Query) - optimum <= band).ToArray();
    }

    private static double DirectedObjective(DirectedPointSolution result, DirectedPointQuery query) => query switch
    {
        DirectedPointQuery.SignedMinimum => result.SignedDistance,
        DirectedPointQuery.Farthest => -result.Distance,
        _ => result.Distance,
    };

    private static double DirectedLimit(double limit, DirectedPointQuery query) =>
        query == DirectedPointQuery.Farthest ? -limit : limit;

    private readonly record struct DirectedQueryFrame(PointQueryMetric Metric, Vector3d Along, Vector3d Transverse);
}
