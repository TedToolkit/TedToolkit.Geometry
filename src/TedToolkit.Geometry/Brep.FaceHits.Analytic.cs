// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts query/brep.rs::plane_crossing and face_class and surface/cone/p1.rs::line_crossings and segment_misses_by.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private readonly record struct FaceRayPoint(Point3d Point, BrepFaceId? AnalyticFace = null);

    // A false result reserves both solves for a shallow, grazing or endpoint contact.
    private static bool TryReadAnalyticCrossings(BrepFaceId face, PlanarSurface3d? plane, CylinderFaceLabel? cylinder,
        Line3d ray, double far, double reach, List<FaceRayPoint> points)
    {
        if (plane is not null)
        {
            var normal = plane.Normal;
            var across = normal.Dot(ray.Direction);
            if (!double.IsFinite(across) || Math.Abs(across) < .05)
                return false;
            var station = normal.Dot(plane.Origin.OffsetFrom(ray.Origin)) / across;
            if (!double.IsFinite(station))
                return false;
            if (station * Math.Abs(across) < -reach || (station - far) * Math.Abs(across) > reach)
                return true;
            if (station <= reach || station >= far - reach)
                return false;
            points.Add(new(ray.Evaluate(station), face));
            return true;
        }

        if (cylinder is null)
            return false;
        var frame = cylinder.Frame;
        var offset = ray.Origin.OffsetFrom(frame.Origin);
        var x = offset.Dot(frame.XAxis);
        var y = offset.Dot(frame.YAxis);
        var dx = ray.Direction.Dot(frame.XAxis);
        var dy = ray.Direction.Dot(frame.YAxis);
        var radialSpeedSquared = dx * dx + dy * dy;
        if (!(radialSpeedSquared >= .003))
            return false;
        var at = -(x * dx + y * dy) / radialSpeedSquared;
        var nearest = double.Hypot(x + at * dx, y + at * dy);
        var radius = cylinder.Radius;
        if (!double.IsFinite(nearest) || !double.IsFinite(at))
            return false;
        if (nearest > radius + reach)
            return true;
        if (nearest > radius - reach)
            return false;
        var half = Math.Sqrt(radius * radius - nearest * nearest) / Math.Sqrt(radialSpeedSquared);
        var first = at - half;
        var last = at + half;
        // A single uncertain root leaves both crossings to the general solver.
        if (!ClearOfEnds(first) || !ClearOfEnds(last))
            return false;
        if (0 < first && first < far)
            points.Add(new(ray.Evaluate(first), face));
        if (0 < last && last < far)
            points.Add(new(ray.Evaluate(last), face));
        return true;

        bool ClearOfEnds(double t) => double.IsFinite(t) && Math.Abs(t) > reach && Math.Abs(t - far) > reach;
    }

    private static bool SegmentMissesCylinder(CylinderFaceLabel cylinder, Point3d start, Point3d end, double tolerance)
    {
        var frame = cylinder.Frame;
        var from = start.OffsetFrom(frame.Origin);
        var to = end.OffsetFrom(frame.Origin);
        var size = 1 + Math.Max(from.Length, to.Length) + cylinder.Radius;
        var margin = tolerance + 1e-9 * size;
        if (!double.IsFinite(margin))
            return false;
        var ax = from.Dot(frame.XAxis);
        var ay = from.Dot(frame.YAxis);
        var bx = to.Dot(frame.XAxis);
        var by = to.Dot(frame.YAxis);
        if (Math.Max(double.Hypot(ax, ay), double.Hypot(bx, by)) < cylinder.Radius - margin)
            return true;
        var dx = bx - ax;
        var dy = by - ay;
        var span = dx * dx + dy * dy;
        var station = span > 0 ? Math.Clamp(-(ax * dx + ay * dy) / span, 0, 1) : 0;
        return double.Hypot(ax + station * dx, ay + station * dy) > cylinder.Radius + margin;
    }

    private BrepFacePointLocation? ClassifyAnalyticRayPoint(BrepFaceId id, Point3d point, double zone,
        PreparedBrepRayQueries preparation)
    {
        var face = GetFace(id);
        try
        {
            SurfacePointDrop drop;
            var found = face.Plane is { } plane
                ? plane.TryDropPoint(point, out drop)
                : face.Surface.TryDropPoint(point, out drop);
            if (!found || !(drop.Distance <= zone))
                return null;
            return preparation.ReadRayClassifier(id)?.ClassifyUv(drop.Parameters, zone).Location;
        }
        catch (ArithmeticException)
        {
            // An unresolved projection or trim classification still has the full topology query.
            return null;
        }
    }
}
