// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts rail placement from SolidCore's blend_corner/mixed.rs and the seeded crossing in fillet_geom/p2.rs.

namespace TedToolkit.Geometry;

internal readonly record struct MixedRoundRailSite(double U, Point3d Point);

internal readonly record struct MixedRoundRailPlacement(double PlaneV, double WallV, MixedRoundRailSite Crossing,
    MixedRoundRailSite TrimEnd, MixedRoundRailSite SeamEnd, double TrimEndOnOppositeRailU);

internal readonly record struct MixedRoundCornerPlacement(MixedRoundRailPlacement Convex, MixedRoundRailPlacement Concave);

internal static partial class MixedRoundCorner
{
    // The rounds run along U. The crossing seed identifies the neighborhood selected by the two original edges.
    internal static bool TryLocateRails(BSplineSurface convex, BSplineSurface concave, Plane3d plane, Point3d vertex,
        Vector3d seamDirection, Point3d crossingSeed, double tolerance, out MixedRoundCornerPlacement placement)
    {
        placement = default;
        if (!plane.IsValid || !vertex.IsFinite || !crossingSeed.IsFinite ||
            !seamDirection.TryNormalizeDirection(out var alongSeam) || !(tolerance > 0 && double.IsFinite(tolerance)))
            return false;

        try
        {
            if (!TryReadRails(convex, plane, tolerance, out var convexRails) ||
                !TryReadRails(concave, plane, tolerance, out var concaveRails) ||
                !TryCrossCommonRails(convexRails.OnPlane, concaveRails.OnPlane, crossingSeed, tolerance, out var shared))
                return false;

            var crossing = shared.FirstPoint;
            var extension = crossing.OffsetFrom(vertex).Length + 1;
            var reach = 4 * extension;
            if (!double.IsFinite(reach))
                return false;
            var projection = PlaneProjection3d.Parallel(plane.Origin, plane.Normal);
            if (!TryCrossRailWall(convexRails.OnWall, ExtendRail(concaveRails.OnPlane, extension),
                    projection, crossing, reach, tolerance, out var convexTrim) ||
                !TryCrossRailWall(concaveRails.OnWall, ExtendRail(convexRails.OnPlane, extension),
                    projection, crossing, reach, tolerance, out var concaveTrim))
                return false;

            var seam = new BSplineCurve(1, [vertex.Along(alongSeam, -reach), vertex.Along(alongSeam, reach)], [-reach, -reach, reach, reach]);
            if (!TryCrossSeam(convexRails.OnWall, seam, beforeVertex: false, tolerance, out var convexEnd) ||
                !TryCrossSeam(concaveRails.OnWall, seam, beforeVertex: true, tolerance, out var concaveEnd))
                return false;

            placement = new(
                new(convexRails.PlaneV, convexRails.WallV, new(shared.FirstParameter, crossing),
                    new(convexTrim.FirstParameter, convexTrim.FirstPoint), convexEnd, convexTrim.SecondParameter),
                new(concaveRails.PlaneV, concaveRails.WallV, new(shared.SecondParameter, shared.SecondPoint),
                    new(concaveTrim.FirstParameter, concaveTrim.FirstPoint), concaveEnd, concaveTrim.SecondParameter));
            return true;
        }
        catch (ArithmeticException)
        {
            return false;
        }
        catch (ArgumentException)
        {
            return false;
        }
    }

    private static bool TryReadRails(BSplineSurface round, Plane3d plane, double tolerance,
        out (BSplineCurve OnPlane, BSplineCurve OnWall, double PlaneV, double WallV) rails)
    {
        rails = default;
        var (lower, upper) = round.DomainV;
        var minimum = round.CreateIsoCurveAtV(lower);
        var maximum = round.CreateIsoCurveAtV(upper);
        var minimumOnPlane = LiesOnPlane(minimum);
        if (minimumOnPlane == LiesOnPlane(maximum))
            return false;
        rails = minimumOnPlane ? (minimum, maximum, lower, upper) : (maximum, minimum, upper, lower);
        return true;

        bool LiesOnPlane(BSplineCurve curve)
        {
            foreach (var point in curve.ControlPoints)
                if (!(Math.Abs(point.OffsetFrom(plane.Origin).Dot(plane.Normal)) <= tolerance))
                    return false;
            return true;
        }
    }

    private static BSplineCurve ExtendRail(BSplineCurve rail, double distance) =>
        rail.ExtendByDistance(distance, CurveEnd.Start).ExtendByDistance(distance, CurveEnd.End);

    private static bool TryCrossCommonRails(BSplineCurve first, BSplineCurve second, Point3d seed, double tolerance,
        out SplineCurveIntersection crossing)
    {
        crossing = default;
        var best = double.PositiveInfinity;
        var hits = first.IntersectCurve(second, tolerance);
        foreach (var hit in hits.Points)
        {
            var distance = hit.FirstPoint.OffsetFrom(seed).Length;
            if (distance >= best)
                continue;
            best = distance;
            crossing = hit;
        }
        return double.IsFinite(best);
    }

    private static bool TryCrossRailWall(BSplineCurve rail, BSplineCurve wallBase, PlaneProjection3d projection,
        Point3d seed, double reach, double tolerance, out CurvePairWitness match)
    {
        match = default;
        var best = double.PositiveInfinity;
        // A normal extrusion is intersected by matching the orthogonal projections of both rails.
        var hits = rail.IntersectProjectedCurve(wallBase, projection, tolerance);
        foreach (var hit in hits.Points)
        {
            var witness = hit.Witness;
            var height = witness.FirstPoint.OffsetFrom(witness.SecondPoint).Dot(projection.Axis);
            var distance = witness.FirstPoint.OffsetFrom(seed).Length;
            if (Math.Abs(height) > reach + tolerance || distance >= best)
                continue;
            best = distance;
            match = witness;
        }
        return double.IsFinite(best);
    }

    private static bool TryCrossSeam(BSplineCurve rail, BSplineCurve seam, bool beforeVertex, double tolerance,
        out MixedRoundRailSite site)
    {
        site = default;
        var best = double.PositiveInfinity;
        foreach (var hit in rail.IntersectCurve(seam, tolerance).Points)
        {
            var offset = hit.SecondParameter;
            if ((offset < 0) != beforeVertex || offset == 0 || Math.Abs(offset) >= best)
                continue;
            best = Math.Abs(offset);
            site = new(hit.FirstParameter, hit.FirstPoint);
        }
        return double.IsFinite(best);
    }
}
