// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts closest_point_to_ray in SolidCore's query/curve.rs.

namespace TedToolkit.Geometry;

/// <summary>The closest approach between a bounded curve and a forward ray.</summary>
/// <param name="Parameter">The original curve parameter.</param>
/// <param name="Side">The evaluation side at that parameter.</param>
/// <param name="Point">The point on the curve.</param>
/// <param name="PointOnRay">The closest point on the forward ray, which can be its origin.</param>
/// <param name="Distance">The model-space distance between the two points.</param>
public readonly record struct CurveRayClosestPoint(double Parameter, SplineKnotSide Side, Point3d Point, Point3d PointOnRay, double Distance);

/// <summary>Measures the distance between spatial curves and forward rays.</summary>
public static class CurveRayQueries
{
    /// <summary>Finds the closest pair between a bounded part of a curve and a forward ray.</summary>
    /// <param name="curve">A spline, line, polyline, Hermite curve, or analytic conic.</param>
    /// <param name="origin">The finite start of the ray.</param>
    /// <param name="direction">The finite nonzero forward direction. Its magnitude does not affect the result.</param>
    /// <param name="tolerance">The positive finite model-space tolerance for the pair search.</param>
    /// <param name="interval">A closed source interval, or null for the natural domain. Required for an infinite line.</param>
    /// <returns>The closest pair in the original curve coordinates, or null if the search finds no pair.</returns>
    /// <exception cref="ArgumentNullException">The curve is null.</exception>
    /// <exception cref="ArgumentException">The origin or the direction is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The interval or tolerance is invalid.</exception>
    /// <exception cref="NotSupportedException">The curve does not provide a supported finite spline form.</exception>
    /// <exception cref="ArithmeticException">The curve, ray section or solution exceeds the available precision.</exception>
    public static CurveRayClosestPoint? FindClosestPointToRay(this ICurve3d curve, Point3d origin, Vector3d direction,
        double tolerance = 1e-8, ParameterInterval? interval = null)
    {
        if (!direction.TryNormalizeDirection(out var unit))
            throw new ArgumentException("The ray requires a finite nonzero direction.", nameof(direction));
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        var domain = AnalyticCurvePointQueries.ValidateSearch(curve, origin, default, interval);
        if (domain.Length < 0 || !double.IsFinite(domain.Length))
            throw new ArgumentOutOfRangeException(nameof(interval));
        if (domain.Length == 0)
        {
            var side = domain.Min == curve.DomainEnd ? SplineKnotSide.Left : SplineKnotSide.Right;
            return Project(domain.Min, side, curve.Evaluate(domain.Min, side));
        }

        var (spline, solveDomain, originalParameters) = ExactCurveSplineForm.Read(curve, domain) ??
            throw new NotSupportedException("A finite analytic conic or an exact Cartesian spline is required.");
        var reach = 0d;
        // A positive-weight convex hull bounds the distance to every point of the curve.
        foreach (var control in spline.ControlPoints)
            reach = Math.Max(reach, control.OffsetFrom(origin).Length);
        var end = origin.Along(unit, Math.BitIncrement(reach + 1));
        if (!end.IsFinite || end == origin)
            throw new ArithmeticException("The finite ray section cannot be represented.");

        var ray = new LineSegment3d(origin, end).ToBSplineCurve();
        if (spline.FindClosestPairForRay(ray, solveDomain, tolerance) is not { } witness)
            return null;
        if (originalParameters)
            return Project(witness.FirstParameter, witness.FirstSide, witness.FirstPoint);

        // Rational conic spans trace the same shape under a different parameterization.
        var hits = curve.SolvePoint(witness.FirstPoint, new(SingleResult: true), domain);
        return hits.Length == 0 ? null : Project(hits[0].Parameters.Min, hits[0].Side, hits[0].Point);

        CurveRayClosestPoint Project(double parameter, SplineKnotSide side, Point3d point)
        {
            var along = Math.Max(0, point.OffsetFrom(origin).Dot(unit));
            var onRay = origin.Along(unit, along);
            var distance = point.OffsetFrom(onRay).Length;
            if (!double.IsFinite(distance))
                throw new ArithmeticException("The distance to the ray exceeds the finite range.");
            return new(parameter, side, point, onRay, distance);
        }
    }
}

public sealed partial class BSplineCurve
{
    internal CurvePairWitness? FindClosestPairForRay(BSplineCurve ray, ParameterInterval domain, double tolerance)
    {
        var pairs = FindPairExtrema(ray, null, new(tolerance, null, true), domain, null);
        return pairs.Length == 0 ? null : pairs[0].Start;
    }
}

public sealed partial class Brep
{
    /// <summary>Finds the spatial point on a trimmed topological edge closest to a forward ray.</summary>
    /// <param name="edge">The topological edge to query.</param>
    /// <param name="origin">The finite start of the ray.</param>
    /// <param name="direction">The finite nonzero forward direction.</param>
    /// <returns>The closest pair using the original edge parameter, or null if the search finds no pair.</returns>
    /// <remarks>An exact edge uses the body tolerance for the numeric search.</remarks>
    /// <exception cref="ArgumentException">The ray is invalid.</exception>
    /// <exception cref="NotSupportedException">The edge cannot supply a supported finite curve.</exception>
    /// <exception cref="ArithmeticException">The distance exceeds the available precision.</exception>
    public CurveRayClosestPoint? FindClosestEdgePointToRay(BrepEdgeId edge, Point3d origin, Vector3d direction)
    {
        var geometry = GetEdge(edge);
        return geometry.Curve.FindClosestPointToRay(origin, direction,
            geometry.Tolerance > 0 ? geometry.Tolerance : Tolerance, geometry.Interval);
    }
}
