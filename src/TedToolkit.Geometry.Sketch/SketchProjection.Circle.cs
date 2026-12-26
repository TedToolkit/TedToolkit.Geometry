// SPDX-FileCopyrightText: Copyright (c) 2026 SolidCraft contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts cad-geom/src/sketch.rs::closed_arc_circle and sketch/src/link.rs::saved_circle_partition.

namespace TedToolkit.Geometry.Sketch;

public static partial class SketchConstraintSolver
{
    // The held partition, not the new kernel seam, names the pieces of a timeline profile.
    // Feed the exact authored arcs back through the ordinary remap so constraints, offsets
    // and shared points all see the same identity, including opposite stored traversals.
    private static bool KeepProjectedCirclePartition(SketchSolveRequest2d authored, SketchPoint2d[] oldPoints,
        int[] ownedPoints, LinkCurve[] old, SketchPoint2d[] freshPoints, LinkCurve[] fresh, CancellationToken cancellationToken,
        out SketchSolveRequest2d retained, out SketchLinkedCurveMatch2d[] correspondence)
    {
        retained = default;
        correspondence = [];
        if (!ReadProjectedCircle(old, oldPoints, ownedPoints.Length, cancellationToken, out var center, out var radius) ||
            !ReadProjectedCircle(fresh, freshPoints, freshPoints.Length, cancellationToken, out var next, out var actual))
            return false;
        var tolerance = 1e-8 * (1 + radius);
        if (center.DistanceTo(next) > tolerance || Math.Abs(radius - actual) > tolerance)
            return false;

        var layout = new LinkGeometryBuilder();
        foreach (var point in ownedPoints)
            layout.Points.Add(oldPoints[point]);
        correspondence = new SketchLinkedCurveMatch2d[old.Length];
        for (var i = 0; i < old.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var before = old[i].Address;
            var after = layout.Append(authored, before, point => Array.BinarySearch(ownedPoints, point), linked: true);
            correspondence[i] = new(before, after);
        }
        retained = layout.ToRequest();
        return true;
    }

    // Certify a single CCW turn with unique predecessors and successors by position.
    // Coincident points can have different local addresses in successive projections.
    private static bool ReadProjectedCircle(LinkCurve[] arcs, SketchPoint2d[] points, int ownedCount,
        CancellationToken cancellationToken, out Point2d center, out double radius)
    {
        static bool Finite(Point2d p) => double.IsFinite(p.X) && double.IsFinite(p.Y);

        center = default;
        radius = 0;
        if (arcs.Length is < 2 or > 512 || arcs.Any(arc => arc.Address.Kind != SketchCurveKind2d.Arc) ||
            arcs.SelectMany(arc => arc.Points).Distinct().Count() != ownedCount)
            return false;
        center = points[arcs[0].Center].Position;
        radius = points[arcs[0].Points[1]].Position.DistanceTo(center);
        var tolerance = 1e-8 * (1 + radius);
        if (!Finite(center) || !double.IsFinite(radius) || radius <= tolerance)
            return false;

        var sweep = 0d;
        foreach (var arc in arcs)
        {
            cancellationToken.ThrowIfCancellationRequested();
            // Start and End in a LinkCurve follow traversal. The authored arc
            // keeps its counterclockwise span when traversed in reverse.
            var c = points[arc.Center].Position;
            var a = points[arc.Points[1]].Position;
            var b = points[arc.Points[2]].Position;
            if (!Finite(c) || !Finite(a) || !Finite(b) || c.DistanceTo(center) > tolerance ||
                Math.Abs(a.DistanceTo(center) - radius) > tolerance ||
                Math.Abs(b.DistanceTo(center) - radius) > tolerance || a.DistanceTo(b) <= tolerance)
                return false;

            var predecessors = 0;
            var successors = 0;
            foreach (var other in arcs)
            {
                if (a.DistanceTo(points[other.Points[2]].Position) <= tolerance)
                    predecessors++;
                if (b.DistanceTo(points[other.Points[1]].Position) <= tolerance)
                    successors++;
            }
            if (predecessors != 1 || successors != 1)
                return false;
            sweep += SketchArc2d.CounterclockwiseSweep(a.OffsetFrom(center), b.OffsetFrom(center));
        }
        return Math.Abs(sweep - Math.Tau) <= 1e-8;
    }
}
