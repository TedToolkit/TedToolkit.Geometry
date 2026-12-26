// SPDX-FileCopyrightText: Copyright (c) 2026 SolidCraft contributors
// SPDX-License-Identifier: Apache-2.0
// Replays wire_modify.rs::remap_trim_constraints and wire_fillet.rs::fillet_drawn_lines
// with the contact variants in wire_solve_tests.rs.

using Kind = TedToolkit.Geometry.Sketch.WireConstraintKind;

namespace TedToolkit.Geometry.Sketch.Tests;

internal sealed class SpatialWireTrimParityTests
{
    private static readonly Plane3d Ground = new(default, new(0, 0, 1));
    private static readonly Plane3d Side = new(default, new(1, 0, 0));
    private static readonly WireTrimSource3d Line = new(0);
    private static readonly WireTrimSource3d Arc = new(0, IsArc: true);

    [Test]
    public async Task Should_split_a_line_and_keep_the_free_tangencies_on_the_original_segment()
    {
        var sketch = LineContacts();
        var edit = SketchConstraintSolver.TrimWire(sketch, Line, .25, .75);
        var output = edit.Request;
        var first = output.Segments[0];
        var last = output.Segments[1];
        var rows = output.Constraints.ToArray();
        var ids = edit.ConstraintMap;
        var kept = edit.Kept;
        var created = edit.Created;
        var startCut = output.Points[first.End];
        var endCut = output.Points[last.Start];
        var at = output.PointTarget;
        var solved = SketchConstraintSolver.SolveWires(output);
        var second = SketchConstraintSolver.TrimWire(output, new(1), .5, 1);
        var shortened = second.Request.Constraints.ToArray();
        var released = second.Request.PointTarget;
        await Assert.That(kept == Line && created == new WireTrimSource3d(1)).IsTrue();
        await Assert.That(ids.SequenceEqual([0, 1, 2, 3, 4, 5, -1])).IsTrue();
        await Assert.That(startCut).IsEqualTo(new Point3d(2, 0, 0));
        await Assert.That(endCut).IsEqualTo(new Point3d(6, 0, 0));
        await Assert.That(rows[0].First).IsEqualTo(0);
        await Assert.That(rows[1].First).IsEqualTo(0);
        await Assert.That(rows[2].First).IsEqualTo(0);
        await Assert.That(rows[3].First).IsEqualTo(1);
        await Assert.That(rows[4].First).IsEqualTo(1);
        await Assert.That(rows[4].SecondIsReference).IsTrue();
        await Assert.That(rows[5].First).IsEqualTo(last.End);
        await Assert.That(at?.Point).IsEqualTo(last.End);
        await Assert.That(solved.Succeeded).IsTrue();
        await Assert.That(shortened.Length).IsEqualTo(3);
        await Assert.That(released is null).IsTrue();
    }

    [Test]
    public async Task Should_drop_the_removed_tip_and_keep_its_opposite_under_the_original_id()
    {
        var request = LineContacts();
        var edit = SketchConstraintSolver.TrimWire(request, Line, 0, .25);
        var kept = edit.Request.Constraints.ToArray();
        var positions = edit.Request.Points.ToArray();
        var map = edit.PointMap;
        var flags = edit.ConstraintMap;
        var created = edit.Created;
        var remaining = edit.Request.Segments[0];
        var held = SketchConstraintSolver.IsWireEndHeld(edit.Request, Line, WireEnd3d.End);
        var free = !SketchConstraintSolver.IsWireEndHeld(edit.Request, Line, WireEnd3d.Start);
        await Assert.That(positions.Length).IsEqualTo(2);
        await Assert.That(positions[remaining.Start]).IsEqualTo(new Point3d(2, 0, 0));
        await Assert.That(positions[remaining.End]).IsEqualTo(new Point3d(8, 0, 0));
        await Assert.That(map.SequenceEqual([-1, 0])).IsTrue();
        await Assert.That(flags.SequenceEqual([0, 1, -1, 2, 3, 4, -1])).IsTrue();
        await Assert.That(kept[3].First).IsEqualTo(0);
        await Assert.That(kept[4].First).IsEqualTo(remaining.End);
        await Assert.That(created is null && held && free).IsTrue();
    }

    [Test]
    public async Task Should_route_the_arc_tip_in_both_tangent_layouts_and_forget_its_middle_fit_point()
    {
        var request = new WireSolveRequest3d([new(1, 0, 0), new(0, 1, 0), new(-1, 0, 0), new(-1, -2, 0), new(-1, 0, 0)])
        {
            Segments = [new(3, 4)],
            Arcs = [new(0, 1, 2)],
            References = [WireReference3d.FromLine(new(-1, -2, 0), new(-1, 2, 0)),
                WireReference3d.FromCircle(new(Frame3d.Identity.Translate(new(-2, 0, 0)), 1))],
            Constraints =
            [
                new(Kind.TangentArcToPlane, 0) { ArcEnd = WireEnd3d.End, Plane = Ground },
                new(Kind.TangentArcToSegment, 0, 0) { ArcEnd = WireEnd3d.End, SecondIsReference = true },
                new(Kind.TangentArcToArc, 0, 1) { ArcEnd = WireEnd3d.End, SecondIsReference = true },
                new(Kind.Tangent, 0, 0) { SegmentEnd = WireEnd3d.End, ArcEnd = WireEnd3d.End },
                new(Kind.ArcRadius, 0) { Value = 1 },
                new(Kind.Fix, 1) { Position = new(0, 1, 0) },
                new(Kind.TangentArcToPlane, 0) { ArcEnd = WireEnd3d.Start, Plane = Ground },
            ],
        };
        var edit = SketchConstraintSolver.TrimWire(request, Arc, .25, .75);
        var rows = edit.Request.Constraints.ToArray();
        var first = edit.Request.Arcs[0];
        var last = edit.Request.Arcs[1];
        var map = edit.PointMap;
        var indices = edit.ConstraintMap;
        var a = edit.Request.Points[first.End];
        var b = edit.Request.Points[last.Start];
        var solved = SketchConstraintSolver.SolveWires(edit.Request);
        var endRemoved = SketchConstraintSolver.TrimWire(request, Arc, .75, 1);
        var afterRemoval = endRemoved.ConstraintMap;
        var startRemoved = SketchConstraintSolver.TrimWire(request, Arc, 0, .25);
        var afterStart = startRemoved.ConstraintMap;
        await Assert.That(indices.SequenceEqual([0, 1, 2, 3, 4, -1, 5])).IsTrue();
        await Assert.That(map[1]).IsEqualTo(-1);
        await Assert.That(rows.Select(item => item.First).SequenceEqual([1, 1, 1, 0, 0, 0])).IsTrue();
        await Assert.That(rows[2].Second).IsEqualTo(1);
        await Assert.That(rows[2].SecondIsReference).IsTrue();
        await Assert.That(rows[3].Second).IsEqualTo(1);
        await Assert.That(last.End).IsEqualTo(map[2]);
        await Assert.That(first.Start).IsEqualTo(map[0]);
        var x = Math.Sqrt(.5);
        await Assert.That(Math.Abs(a.X - x) + Math.Abs(a.Y - x) + Math.Abs(b.X + x) + Math.Abs(b.Y - x)).IsLessThan(1e-10);
        await Assert.That(solved.Succeeded).IsTrue();
        await Assert.That(afterRemoval.SequenceEqual([-1, -1, -1, -1, 0, -1, 1])).IsTrue();
        await Assert.That(afterStart.SequenceEqual([0, 1, 2, 3, 4, -1, -1])).IsTrue();
    }

    [Test]
    public async Task Should_reindex_other_curves_and_splines_without_confusing_reference_slots_with_drawn_ids()
    {
        var source = new WireSolveRequest3d([new(0, 0, 0), new(1, 0, 0), new(0, 1, 0), new(1, 1, 0),
            new(1, 2, 1), new(2, 2, 1), new(3, 2, 1)])
        {
            Segments = [new(0, 1), new(2, 3)],
            Splines = [new([4, 5, 6], 2)],
            References = [WireReference3d.FromLine(default, new(1, 0, 0))],
            Constraints =
            [
                new(Kind.TangentSegmentEndToPlane, 0) { Plane = Ground },
                new(Kind.PerpendicularToPlane, 1) { Plane = Side },
                new(Kind.Parallel, 1, 0) { SecondIsReference = true },
                new(Kind.PointOnLine, 2, 0),
                new(Kind.PointOnLine, 2, 0) { SecondIsReference = true },
                new(Kind.TangentSplineToSegment, 0, 1),
            ],
        };
        var edit = SketchConstraintSolver.TrimWire(source, Line, 0, 1);
        var mapped = edit.PointMap;
        var selected = edit.ConstraintMap;
        var constraints = edit.Request.Constraints.ToArray();
        var spline = edit.Request.Splines[0].Points;
        var empty = edit.Kept is null && edit.Created is null;
        await Assert.That(empty).IsTrue();
        await Assert.That(mapped.SequenceEqual([-1, -1, 0, 1, 2, 3, 4])).IsTrue();
        await Assert.That(spline.SequenceEqual([2, 3, 4])).IsTrue();
        await Assert.That(selected.SequenceEqual([-1, 0, 1, -1, 2, 3])).IsTrue();
        await Assert.That(constraints[0].First).IsEqualTo(0);
        await Assert.That(constraints[1].SecondIsReference).IsTrue();
        await Assert.That(constraints[2].First).IsEqualTo(0);
        await Assert.That(constraints[3].Second).IsEqualTo(0);
    }

    [Test]
    public async Task Should_hold_only_the_picked_contact_and_apply_the_fillet_callers_distinct_plane_rule()
    {
        Point3d[] points = [default, new(3, 0, 0), new(3, 0, 0), new(3, 4, 0), new(10, 0, 0), new(11, 0, 0)];
        WireSegment3d[] lines = [new(0, 1), new(2, 3), new(4, 5)];
        var plane = new WireConstraint3d(Kind.TangentSegmentEndToPlane, 0) { Plane = Ground, SegmentEnd = WireEnd3d.End };
        var tip = new WireConstraint3d(Kind.TangentSegmentEndToArc, 0, 0) { SecondIsReference = true, SegmentEnd = WireEnd3d.End };
        var request = new WireSolveRequest3d(points)
        {
            Segments = lines,
            References = [WireReference3d.FromCircle(new(default, 3))],
            Constraints = [plane, new(Kind.PerpendicularToPlane, 0) { Plane = Side }, tip],
        };
        var start = SketchConstraintSolver.IsWireEndHeld(request, Line, WireEnd3d.Start);
        var end = SketchConstraintSolver.IsWireEndHeld(request, Line, WireEnd3d.End);
        var conflict = SketchConstraintSolver.FindWireCornerConflict(request, 0, WireEnd3d.End, 1, WireEnd3d.Start);
        var otherTip = SketchConstraintSolver.FindWireCornerConflict(request, 0, WireEnd3d.Start, 1, WireEnd3d.Start);
        var paired = new WireSolveRequest3d(points)
        {
            Segments = lines, Constraints = [plane, new(Kind.EqualLength, 0, 1), new(Kind.EqualLength, 2, 1)],
        };
        var external = SketchConstraintSolver.FindWireCornerConflict(paired, 0, WireEnd3d.End, 1, WireEnd3d.Start);
        await Assert.That(!start && end).IsTrue();
        await Assert.That(conflict).IsEqualTo(2);
        await Assert.That(otherTip is null).IsTrue();
        await Assert.That(external).IsEqualTo(2);
    }

    [Test]
    public async Task Should_test_geometric_neighbors_in_the_wire_space_and_remove_equal_length_after_a_split()
    {
        var request = new WireSolveRequest3d([default, new(4, 0, 0), new(9, 0, 0), new(9, 1, 0)])
        {
            PointSpaces = [WireSpace3d.Component, WireSpace3d.Component, WireSpace3d.World, WireSpace3d.World],
            Segments = [new(0, 1), new(2, 3)],
        };
        var separated = SketchConstraintSolver.IsWireEndHeld(request, Line, WireEnd3d.End);
        var touching = SketchConstraintSolver.IsWireEndHeld(request, Line, WireEnd3d.End, Frame3d.Identity.Translate(new(5, 0, 0)));
        var held = new WireSolveRequest3d(request.Points)
        {
            Segments = request.Segments, PointSpaces = request.PointSpaces,
            References = [WireReference3d.FromLine(default, new(4, 0, 0))],
            Constraints = [new(Kind.EqualLength, 0, 0) { SecondIsReference = true }],
        };
        var edit = SketchConstraintSolver.TrimWire(held, Line, .25, .75);
        var heldStart = SketchConstraintSolver.IsWireEndHeld(held, Line, WireEnd3d.Start);
        var spaces = edit.Request.PointSpaces.ToArray();
        var lost = edit.ConstraintMap.Single();
        await Assert.That(!separated && touching && heldStart).IsTrue();
        await Assert.That(lost).IsEqualTo(-1);
        await Assert.That(spaces.SequenceEqual([WireSpace3d.Component, WireSpace3d.Component, WireSpace3d.World, WireSpace3d.World,
            WireSpace3d.Component, WireSpace3d.Component])).IsTrue();
    }

    private static WireSolveRequest3d LineContacts() =>
        new(new Point3d[] { default, new(8, 0, 0) })
        {
            Segments = new WireSegment3d[] { new(0, 1) },
            PointTarget = new(1, new(8, 0, 0)),
            References = new WireReference3d[] { WireReference3d.FromCircle(new(Frame3d.Identity.Translate(new(8, 2, 0)), 2)) },
            Constraints = new WireConstraint3d[]
            {
                new(Kind.PerpendicularToPlane, 0) { Plane = Side },
                new(Kind.TangentSegmentToArc, 0, 0) { SecondIsReference = true },
                new(Kind.TangentSegmentEndToPlane, 0) { SegmentEnd = WireEnd3d.Start, Plane = Ground },
                new(Kind.TangentSegmentEndToPlane, 0) { SegmentEnd = WireEnd3d.End, Plane = Ground },
                new(Kind.TangentSegmentEndToArc, 0, 0) { SecondIsReference = true, SegmentEnd = WireEnd3d.End },
                new(Kind.Fix, 1) { Position = new(8, 0, 0) },
                new(Kind.Distance, 0, 1) { Value = 8 },
            },
        };
}
