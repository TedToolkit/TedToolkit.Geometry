// SPDX-FileCopyrightText: Copyright (c) 2026 SolidCraft contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts crates/sketch/src/wire_solve.rs::TangentCurve and cad-geom/src/constraint.rs.

namespace TedToolkit.Geometry.Sketch;

public static partial class SketchConstraintSolver
{
    private static bool IsWireCurveContact(WireConstraintKind kind) => kind is
        WireConstraintKind.TangentSegmentToArc or WireConstraintKind.TangentSegmentEndToArc or
        WireConstraintKind.TangentArcToSegment or WireConstraintKind.TangentArcToArc or
        WireConstraintKind.TangentSplineToSegment or WireConstraintKind.TangentSplineToArc;

    private static void WriteWireCurveContact<T>(WireConstraint3d relation, ReadOnlySpan<ConstraintVector3d<T>> points, Span<T> rows)
        where T : struct, IConstraintScalar<T>
    {
        // Drawn arcs keep all three fit points. Segments and control legs bind the chosen
        // endpoint first. The target follows in its own authored order, including moving arcs.
        var arc = relation.Kind is WireConstraintKind.TangentArcToSegment or WireConstraintKind.TangentArcToArc;
        var target = points[(arc ? 3 : 2)..];
        var run = points[1] - points[0];
        var near = points[0];
        var direction = ConstraintGeometry3d.Unit(run);
        var weight = ConstraintGeometry3d.Weight(run.Length());
        if (arc)
        {
            var chord = points[2] - points[0];
            var center = ConstraintGeometry3d.Circumcenter(points[0], points[1], points[2]);
            near = relation.ArcEnd == WireEnd3d.Start ? points[0] : points[2];
            direction = ConstraintGeometry3d.Unit(run.Cross(chord).Cross(near - center));
            weight = ConstraintGeometry3d.Weight(chord.Length());
        }

        var support = target[1] - target[0];
        if (target.Length == 2)
        {
            ConstraintGeometry3d.PointOnLine(near, target[0], target[1]).CopyTo(rows);
            direction.Cross(ConstraintGeometry3d.Unit(support)).Scale(weight).CopyTo(rows[3..]);
            return;
        }

        var origin = ConstraintGeometry3d.Circumcenter(target[0], target[1], target[2]);
        var normal = support.Cross(target[2] - target[0]);
        if (relation.Kind == WireConstraintKind.TangentSegmentToArc)
        {
            var unit = ConstraintGeometry3d.Unit(normal);
            rows[0] = (points[0] - origin).Dot(unit);
            rows[1] = (points[1] - origin).Dot(unit);
            rows[2] = (origin - points[0]).Cross(direction).Length() - (target[0] - origin).Length();
            return;
        }

        (rows[0], rows[1]) = ConstraintGeometry3d.PointOnCircle(near, target[0], target[1], target[2]);
        var radial = near - origin;
        if (arc)
        {
            var tangent = ConstraintGeometry3d.Unit(normal.Cross(radial));
            direction.Cross(tangent).Scale(weight).CopyTo(rows[2..]);
        }
        else
        {
            rows[2] = direction.Dot(ConstraintGeometry3d.Unit(normal)) * weight;
            rows[3] = direction.Dot(ConstraintGeometry3d.Unit(radial)) * weight;
        }
    }
}
