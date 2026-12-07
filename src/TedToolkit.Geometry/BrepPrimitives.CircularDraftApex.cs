// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts whole-section closure from solidcore/src/primitive/primitive_creation/p2/taper_walls.rs.

namespace TedToolkit.Geometry;

public static partial class BrepPrimitives
{
    private readonly record struct CircularDraftApex(Point3d Point, double Inset);

    private static CircularDraftApex? FindCircularDraftApex(IReadOnlyList<CircularDraftWall> walls, CircularArc3d arc,
        Vector3d normal, double offset, double height, double tolerance)
    {
        // A lone chord can lose its two circle crossings. There is no straight/straight
        // corner event in that arrangement.
        if (!(offset > 0) || walls.Count < 3)
            return null;

        var center = arc.Circle.Center;
        var radius = arc.Circle.Radius;
        var reach = tolerance * offset / (offset + Math.Abs(height));
        var radiusLimit = offset + reach;
        var firstRadial = arc.Circle.Evaluate(arc.StartAngleRadians).OffsetFrom(center);
        CircularDraftApex? earliest = null;
        var refusedCorner = default(Point3d);
        for (var i = 0; i < walls.Count; i++)
        {
            var a = walls[i];
            var b = walls[(i + 1) % walls.Count];
            if (a.IsArc || b.IsArc)
                continue;
            var leftA = normal.Cross(a.Direction);
            var leftB = normal.Cross(b.Direction);
            var dot = leftA.Dot(leftB);
            if (!(Math.Abs(dot) < 1 - 1e-12))
                continue;

            // The line-line joint is affine in inset. Intersect that track with
            // the shrinking circle, using radius as the scale of the polynomial.
            var speed = leftA.Add(leftB).Divide(1 + dot);
            var fromCenter = b.Start.OffsetFrom(center).Divide(radius);
            var baseDistance = fromCenter.Length;
            var (count, first, second) = PolynomialRoots.SolveQuadratic(
                (baseDistance - 1) * (baseDistance + 1), 2 * (fromCenter.Dot(speed) + 1),
                speed.LengthSquared - 1, 1e-13);
            if (count >= 1)
                Consider(first * radius);
            if (count >= 2)
                Consider(second * radius);

            void Consider(double inset)
            {
                if (!(inset > reach && inset <= radiusLimit && radius - inset > tolerance) ||
                    earliest is { } previous && inset >= previous.Inset)
                    return;
                var point = b.Start.Along(speed, inset);
                var radial = point.OffsetFrom(center);
                if (!(Math.Abs(radial.Length - (radius - inset)) <= reach))
                    return;
                var angle = Math.Atan2(normal.Dot(firstRadial.Cross(radial)), firstRadial.Dot(radial));
                if (angle < 0)
                    angle += Math.Tau;
                if (!(angle > 0 && angle < arc.SweepAngle))
                    return;

                // Test the actual wall crossings. A small error against each support
                // separately can hide a large displacement near a narrow corner.
                for (var j = 0; j < walls.Count; j++)
                {
                    var wall = walls[j];
                    if (wall.IsArc)
                        continue;
                    var inward = normal.Cross(wall.Direction);
                    var before = walls[(j + walls.Count - 1) % walls.Count];
                    var after = walls[(j + 1) % walls.Count];
                    if (before.IsArc)
                    {
                        if (!CircleJointAt(wall.Start, wall.Direction, inward, point, inset))
                            return;
                    }
                    else
                    {
                        var priorInward = normal.Cross(before.Direction);
                        var denominator = 1 + priorInward.Dot(inward);
                        if (!(denominator > 1e-12))
                            return;
                        var motion = priorInward.Add(inward).Divide(denominator);
                        if (!(wall.Start.Along(motion, inset).OffsetFrom(point).Length <= reach))
                            return;
                    }
                    if (after.IsArc && !CircleJointAt(wall.End, wall.Direction, inward, point, inset))
                        return;
                }
                earliest = new(point, inset);
                refusedCorner = a.Start;
            }
        }
        if (earliest is { } apex && (1 - apex.Inset / offset) * Math.Abs(height) <= tolerance)
            throw new ExtrusionCornerException(ExtrusionCornerRefusal.WallCloses, refusedCorner);
        return earliest;

        bool CircleJointAt(Point3d joint, Vector3d direction, Vector3d inward, Point3d point, double inset)
        {
            var crossing = DraftLineCircleEnd(joint.Along(inward, inset), direction, center,
                radius - inset, joint.OffsetFrom(center));
            return crossing is { } at && at.OffsetFrom(point).Length <= reach;
        }
    }
}
