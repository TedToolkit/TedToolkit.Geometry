// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts the projected tangent-through-point operation in SmCurve.cpp, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>A point or span whose projected tangent line passes through the projected target.</summary>
/// <param name="Parameters">The closed interval in source parameters, with equal ends for a point.</param>
/// <param name="Point">The spatial curve point at the first parameter.</param>
/// <param name="Direction">The unit projected tangent at the first parameter, oriented along the traversal on the selected side.</param>
/// <param name="Side">The evaluation side at the first parameter.</param>
/// <param name="Residual">The in-plane distance from the target to the tangent line at the first parameter.</param>
public readonly record struct ProjectedTangentSolution(ParameterInterval Parameters, Point3d Point,
    Vector3d Direction, SplineKnotSide Side, double Residual)
{
    /// <summary>Whether the solution covers an interval of source parameters.</summary>
    public bool IsRange => Parameters.Length > 0;
}

public sealed partial class BSplineCurve
{
    /// <summary>Finds the orthogonally projected tangent lines that pass through the projected target.</summary>
    /// <param name="point">The finite target in spatial coordinates.</param>
    /// <param name="projection">A parallel projection with a finite origin and nonzero finite normal.</param>
    /// <param name="distanceTolerance">The finite, nonnegative model-space tolerance used to validate roots.</param>
    /// <param name="interval">A closed subinterval of the active domain, or null for the entire curve.</param>
    /// <param name="singleResult">Whether to keep only the result with the smallest residual, breaking ties by parameter order.</param>
    /// <remarks>
    /// A regular tangent at the projected target qualifies. A stationary projected point uses the first
    /// nonzero one-sided derivative to identify a limiting tangent. A span that projects to one point
    /// contributes no tangent. Distinct tangent lines at a corner or spatial break retain their own results.
    /// </remarks>
    /// <exception cref="ArgumentException">The target or projection is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance or interval is invalid.</exception>
    /// <exception cref="ArithmeticException">The geometry cannot be evaluated at the available precision.</exception>
    public ProjectedTangentSolution[] FindProjectedTangents(Point3d point, PlaneProjection3d projection,
        double distanceTolerance = 1e-9, ParameterInterval? interval = null, bool singleResult = false)
    {
        if (!(distanceTolerance >= 0 && double.IsFinite(distanceTolerance)))
            throw new ArgumentOutOfRangeException(nameof(distanceTolerance));
        var domain = AnalyticCurvePointQueries.ValidateSearch(this, point, default, interval);
        var metric = new PointQueryMetric(point, GetPointQueryNormal(projection));
        var results = new List<ProjectedTangentSolution>();
        if (domain.Length == 0)
        {
            if (domain.Min > DomainStart)
                AddProjectedTangentAt(domain.Min, SplineKnotSide.Left, metric, distanceTolerance, results);
            if (domain.Max < DomainEnd)
                AddProjectedTangentAt(domain.Max, SplineKnotSide.Right, metric, distanceTolerance, results);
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
                var polynomial = BuildPointQueryPolynomial(points, weights, metric, projectedTangent: true);
                if (polynomial.HasDirection)
                    CollectProjectedTangents(min, max, polynomial, metric, distanceTolerance, results);
            }
        }
        if (singleResult && results.Count > 1)
            return [results.MinBy(solution => solution.Residual)];
        return [.. results];
    }

    private void CollectProjectedTangents(double min, double max, PointQueryPolynomial polynomial, PointQueryMetric metric,
        double tolerance, List<ProjectedTangentSolution> results)
    {
        if (polynomial.IsFlat)
        {
            var hasStart = TryProjectedTangentAt(min, SplineKnotSide.Right, metric, tolerance, out var start);
            var hasEnd = TryProjectedTangentAt(max, SplineKnotSide.Left, metric, tolerance, out var end);
            if (hasStart && hasEnd && AreParallelTangents(start.Direction, end.Direction))
            {
                AddProjectedTangent(start with { Parameters = new(min, max) }, results);
                return;
            }
            if (hasStart)
                AddProjectedTangent(start, results);
            if (hasEnd)
                AddProjectedTangent(end, results);
            return;
        }

        if (Math.Abs(polynomial.Coefficients[0]) <= polynomial.Zero)
            AddProjectedTangentAt(min, SplineKnotSide.Right, metric, tolerance, results);
        var previous = min;
        foreach (var fraction in IsolateBernsteinRoots(polynomial.Coefficients, polynomial.Zero))
        {
            var parameter = min + fraction * (max - min);
            if (previous < parameter && parameter < max)
            {
                AddProjectedTangentAt(parameter, SplineKnotSide.Right, metric, tolerance, results);
                previous = parameter;
            }
        }
        if (Math.Abs(polynomial.Coefficients[^1]) <= polynomial.Zero)
            AddProjectedTangentAt(max, SplineKnotSide.Left, metric, tolerance, results);
    }

    private void AddProjectedTangentAt(double parameter, SplineKnotSide side, PointQueryMetric metric,
        double tolerance, List<ProjectedTangentSolution> results)
    {
        if (TryProjectedTangentAt(parameter, side, metric, tolerance, out var solution))
            AddProjectedTangent(solution, results);
    }

    private bool TryProjectedTangentAt(double parameter, SplineKnotSide side, PointQueryMetric metric,
        double tolerance, out ProjectedTangentSolution solution)
    {
        solution = default;
        var (point, tangent) = EvaluateWithDerivative(parameter, side);
        if (!TryRotateTangent(tangent, metric, out var rotatedDirection) &&
            !TryLimitingProjectedDirection(parameter, side, metric, out rotatedDirection))
            return false;

        var gap = metric.Offset(point);
        var scale = gap.MaximumMagnitude;
        var residual = scale == 0 ? 0 : Math.Abs(gap.Divide(scale).Cross(rotatedDirection).Dot(metric.Normal)) * scale;
        if (!double.IsFinite(residual))
            throw new ArithmeticException("The projected tangent residual exceeds the finite range.");
        if (residual > tolerance + 16 * PointQueryRoundoff * scale)
            return false;
        if (!metric.Normal.Cross(rotatedDirection).TryNormalizeDirection(out var direction))
            throw new ArithmeticException("The projected direction is not representable.");
        solution = new(new(parameter), point, direction, side, residual);
        return true;
    }

    private bool TryLimitingProjectedDirection(double parameter, SplineKnotSide side, PointQueryMetric metric,
        out Vector3d direction)
    {
        direction = default;
        // With positive weights, vanishing projected derivatives through the degree imply a constant span.
        Span<Vector3d> derivatives = Degree <= 32 ? stackalloc Vector3d[Degree] : new Vector3d[Degree];
        for (var order = 2; order <= Degree; order++)
        {
            EvaluateDerivatives(parameter, derivatives[..order], side);
            if (!TryRotateTangent(derivatives[order - 1], metric, out direction))
                continue;
            if ((order & 1) == 0 && side == SplineKnotSide.Left)
                direction = direction.Scale(-1);
            return true;
        }
        return false;
    }

    private static bool TryRotateTangent(Vector3d derivative, PointQueryMetric metric, out Vector3d direction)
    {
        direction = default;
        var scale = derivative.MaximumMagnitude;
        return scale > 0 && metric.Measure(derivative.Divide(scale)).TryNormalizeDirection(out direction);
    }

    private void AddProjectedTangent(ProjectedTangentSolution candidate, List<ProjectedTangentSolution> results)
    {
        if (results.Count > 0)
        {
            var last = results[^1];
            var first = candidate.Parameters.Min;
            if (last.Parameters.Max == first && !HasPointQueryBreak(first) &&
                AreParallelTangents(last.Direction, candidate.Direction))
            {
                if (last.IsRange)
                    results[^1] = last with { Parameters = new(last.Parameters.Min, candidate.Parameters.Max) };
                else if (candidate.IsRange || candidate.Side == SplineKnotSide.Right)
                    results[^1] = candidate;
                return;
            }
        }
        results.Add(candidate);
    }

    private static bool AreParallelTangents(Vector3d first, Vector3d second) =>
        first.Cross(second).Length <= 128 * PointQueryRoundoff;
}
