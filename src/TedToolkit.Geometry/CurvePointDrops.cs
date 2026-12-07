// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts SmCurve::DropPoint, DropPointSTEP, and sm_SnapSolToSpecifiedEndpoint in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>Controls a curve-point drop and optional endpoint snapping.</summary>
/// <param name="Query">The closest, normal, or intersection objective.</param>
/// <param name="DistanceTolerance">The nonnegative model-space tolerance for intersection and endpoint snapping.</param>
/// <param name="InitialParameter">An optional finite seed for the local search, clamped to the search interval.</param>
/// <param name="InwardDirection">An optional finite nonzero direction that selects eligible endpoint snaps.</param>
public readonly record struct CurvePointDropOptions(CurvePointQuery Query = CurvePointQuery.Closest,
    double DistanceTolerance = 0, double? InitialParameter = null, Vector3d? InwardDirection = null);

/// <summary>Reports the result of a point drop and the position before optional endpoint snapping.</summary>
/// <param name="Solution">The accepted curve point, with its actual distance to the target, or null.</param>
/// <param name="Projection">The point before snapping, or the rejected local projection when the global search found no point.</param>
public readonly record struct CurvePointDropResult(CurvePointSolution? Solution, CurvePointSolution? Projection);

/// <summary>Drops a spatial point onto a bounded portion of a curve.</summary>
public static class CurvePointDrops
{
    /// <summary>Finds a single curve point with optional local initialization and endpoint snapping.</summary>
    /// <param name="curve">A curve on a surface or a curve supported by <see cref="AnalyticCurvePointQueries.SolvePoint"/>.</param>
    /// <param name="point">The finite target in model space.</param>
    /// <param name="options">The objective, tolerance, optional seed, and optional inward direction.</param>
    /// <param name="interval">A closed subinterval of the curve domain. Required for an infinite line.</param>
    /// <returns>The accepted point with its parameter and knot side, and the projection before snapping when available.</returns>
    /// <remarks>
    /// The seed selects a local branch. A failed local search or an intersection outside the tolerance
    /// triggers a global search. The intersection tolerance applies before snapping. A nearby endpoint
    /// accepts a snap when the inward tangent has a nonnegative dot product with the supplied direction.
    /// The lower endpoint has priority when both endpoints qualify. A rejected endpoint snap rejects
    /// that projection. The result uses the curve's parameterization.
    /// For a curve on a surface, the unseeded search refines candidates from a spatial approximation
    /// and the natural breaks using the composed curve.
    /// </remarks>
    /// <exception cref="ArgumentNullException">The curve is null.</exception>
    /// <exception cref="ArgumentException">The point or inward direction is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The interval, objective, tolerance, or seed is invalid.</exception>
    /// <exception cref="NotSupportedException">The curve is unsupported by the global point solver.</exception>
    /// <exception cref="ArithmeticException">The geometry cannot be evaluated at the available precision.</exception>
    public static CurvePointDropResult DropPoint(this ICurve3d curve, Point3d point,
        CurvePointDropOptions options = default, ParameterInterval? interval = null)
    {
        if (options.Query is not (CurvePointQuery.Closest or CurvePointQuery.Normal or CurvePointQuery.Intersect) ||
            options.InitialParameter is { } initial && !double.IsFinite(initial))
            throw new ArgumentOutOfRangeException(nameof(options));

        var search = new CurvePointSearchOptions(options.Query, options.DistanceTolerance, SingleResult: true);
        var domain = AnalyticCurvePointQueries.ValidateSearch(curve, point, search, interval);
        var inward = default(Vector3d);
        if (options.InwardDirection is { } direction && !direction.TryNormalizeDirection(out inward))
            throw new ArgumentException("A finite nonzero inward direction is required.", nameof(options));

        var localSearch = options.Query == CurvePointQuery.Intersect ? search with { Query = CurvePointQuery.Closest } : search;
        CurvePointSolution? local = null;
        if (options.InitialParameter is { } seed)
        {
            local = BSplineCurve.SolveLocalPointExtremum(curve, point, domain.Clamp(seed), localSearch, domain);
            if (local is { } found && AnalyticCurvePointQueries.MeetsDistanceLimit(found.Distance, search))
                return SnapProjection(curve, point, found, domain, inward, options.DistanceTolerance);
        }

        if (curve is CurveOnSurface embedded)
        {
            var candidate = embedded.FindPointDrop(point, localSearch, domain);
            if (local is { } seeded && (candidate is null || seeded.Distance < candidate.Value.Distance))
                candidate = local;
            return candidate is { } accepted && AnalyticCurvePointQueries.MeetsDistanceLimit(accepted.Distance, search)
                ? SnapProjection(curve, point, accepted, domain, inward, options.DistanceTolerance)
                : new(null, candidate);
        }

        var solutions = curve.SolvePoint(point, search, domain);
        if (solutions.Length == 0)
            return new(null, local);
        var projection = solutions[0] with { Parameters = new(solutions[0].Parameters.Min) };
        return SnapProjection(curve, point, projection, domain, inward, options.DistanceTolerance);
    }

    private static CurvePointDropResult SnapProjection(ICurve3d curve, Point3d point, CurvePointSolution projection,
        ParameterInterval domain, Vector3d inward, double tolerance)
    {
        if (inward == default || tolerance == 0)
            return new(projection, projection);

        var start = SnapEndpoint(domain.Min, SplineKnotSide.Right);
        if (start.Solution is not null)
            return new(start.Solution, projection);
        var end = SnapEndpoint(domain.Max, SplineKnotSide.Left);
        if (end.IsNear)
            return new(end.Solution, projection);
        return new(start.IsNear ? null : projection, projection);

        (bool IsNear, CurvePointSolution? Solution) SnapEndpoint(double parameter, SplineKnotSide side)
        {
            var (endpoint, tangent, _) = BSplineCurve.GetLocalPointJet(curve, parameter, side);
            if (!(endpoint.OffsetFrom(projection.Point).Length < tolerance))
                return (false, null);
            if (tangent.TryNormalizeDirection(out var unit) &&
                (side == SplineKnotSide.Right ? 1 : -1) * unit.Dot(inward) < 0)
                return (true, null);

            var distance = endpoint.OffsetFrom(point).Length;
            if (!double.IsFinite(distance))
                throw new ArithmeticException("The distance to the snapped endpoint exceeds the finite range.");
            return (true, new CurvePointSolution(new(parameter), endpoint, distance) { Side = side });
        }
    }
}
