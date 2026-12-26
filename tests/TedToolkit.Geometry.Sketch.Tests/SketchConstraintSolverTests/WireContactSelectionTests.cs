// SPDX-FileCopyrightText: Copyright (c) 2026 SolidCraft contributors
// SPDX-License-Identifier: Apache-2.0
// Replays wire_solve_tests.rs::tangent_endpoint_order_and_plane_line_endpoint_are_preserved and
// sketch_3d_frame_tests.rs::tangent_in_reopened_mixed_space_component_sketch_picks_local_closer_end.

using Kind = TedToolkit.Geometry.Sketch.WireConstraintKind;

namespace TedToolkit.Geometry.Sketch.Tests.SketchConstraintSolverTests;

internal sealed class WireContactSelectionTests
{
    private static readonly WireConstraint3d LineCircle = new(Kind.TangentSegmentToArc, 0, 0) { SecondIsReference = true };

    [Test]
    public async Task Should_pin_just_one_line_tip_only_when_selected_or_already_on_the_circle()
    {
        var free = Select(new(-10, 1, 0), new(10, 1, 0));
        await Assert.That(free.Kind).IsEqualTo(Kind.TangentSegmentToArc);
        await Assert.That(Select(new(0, 10, 0), new(0, -10, 0)).Kind).IsEqualTo(Kind.TangentSegmentToArc);
        var pinned = LineCircle with { Kind = Kind.TangentSegmentEndToArc };
        await Assert.That(Select(new(0, 10, 0), new(8, 15, 5))).IsEqualTo(pinned);
        await Assert.That(Select(new(1, 2, 3), new(0, -10, 0))).IsEqualTo(pinned with { SegmentEnd = WireEnd3d.End });
        await Assert.That(Select(new(1, 2, 3), new(0, -10, 0), WireEnd3d.Start)).IsEqualTo(pinned);
        await Assert.That(Select(new(-10, 1, 0), new(10, 1, 0), link: true)).IsEqualTo(pinned with { SegmentEnd = WireEnd3d.End });

        static WireConstraint3d Select(Point3d a, Point3d b, WireEnd3d? picked = null, bool link = false) =>
            SketchConstraintSolver.ResolveWireTangent(new([a, b])
            {
                Segments = [new(0, 1)],
                References = [WireReference3d.FromCircle(new(Frame3d.Identity, 10))],
                Constraints = link ? [new(Kind.PointOnArc, 1, 0) { SecondIsReference = true }] : [],
            }, LineCircle, picked);
    }

    [Test]
    public async Task Should_preserve_a_join_of_whole_curves_and_honor_a_tip_picked_on_the_second_operand()
    {
        var pair = new WireConstraint3d(Kind.TangentSegmentToArc, 0, 0);
        var joined = Resolve(pair);
        await Assert.That(joined).IsEqualTo(new WireConstraint3d(Kind.Tangent, 0, 0));
        var chosen = Resolve(pair, target: WireEnd3d.End);
        await Assert.That(chosen).IsEqualTo(new WireConstraint3d(Kind.TangentArcToSegment, 0, 0) { ArcEnd = WireEnd3d.End });
        await Assert.That(Resolve(pair, WireEnd3d.End).Kind).IsEqualTo(Kind.TangentSegmentEndToArc);
        await Assert.That(() => Resolve(pair, WireEnd3d.End, WireEnd3d.Start)).Throws<ArgumentException>();
        await Assert.That(() => Resolve(pair, source: (WireEnd3d)2)).Throws<ArgumentOutOfRangeException>();

        static WireConstraint3d Resolve(WireConstraint3d pair, WireEnd3d? source = null, WireEnd3d? target = null) =>
            SketchConstraintSolver.ResolveWireTangent(new([new(1, 0, 0), new(1, 1, 0),
                new(1, 0, 0), new(0, 1, 0), new(-1, 0, 0)])
            {
                Segments = [new(0, 1)],
                Arcs = [new(2, 3, 4)],
            }, pair, source, target);
    }

    [Test]
    public async Task Should_resolve_authored_joins_before_the_solve_and_refuse_unjoined_whole_drawn_pairs()
    {
        await Assert.That(() => Choose(false)).Throws<ArgumentException>();
        var chosen = Choose(true);
        await Assert.That(chosen.Kind).IsEqualTo(Kind.Tangent);
        await Assert.That(chosen.SegmentEnd).IsEqualTo(WireEnd3d.End);
        await Assert.That(chosen.ArcEnd).IsEqualTo(WireEnd3d.End);

        static WireConstraint3d Choose(bool joined) =>
            SketchConstraintSolver.ResolveWireTangent(new([new(-1, 5, 0), new(-1, 6, 0),
                new(1, 0, 0), new(0, 1, 0), new(-1, 0, 0)])
            {
                Segments = [new(0, 1)],
                Arcs = [new(2, 3, 4)],
                Constraints = joined ? [new(Kind.Coincident, 4, 1)] : [],
            }, new(Kind.TangentArcToSegment, 0, 0));
    }

    [Test]
    public async Task Should_use_the_resolved_sketch_frame_and_ignore_an_unrelated_world_wire()
    {
        var sketch = SketchConstraintSolver.Solve(new SketchSolveRequest2d([new(new(0, 0)), new(new(20, 0))])
        {
            Segments = [new(0, 1)],
        });
        var relation = new WireConstraint3d(Kind.TangentSplineToSegment, 0, 0) { SecondIsReference = true };
        var selected = Select(Frame3d.Identity);
        await Assert.That(selected.SegmentEnd).IsEqualTo(WireEnd3d.Start);
        if (!Frame3d.TryCreate(new(20, 30, 40), new(0, 1, 0), new(-1, 0, 0), out var moved))
            throw new InvalidOperationException("The moved sketch should retain its orthogonal axes.");
        await Assert.That(Select(moved).SegmentEnd).IsEqualTo(WireEnd3d.End);
        await Assert.That(() => Select(null)).Throws<InvalidOperationException>();

        WireConstraint3d Select(Frame3d? frame) => SketchConstraintSolver.ResolveWireTangent(new([
            new(0, 1, 0), new(5, 10, 0), new(10, 20, 0), new(15, 35, 0), new(20, 40, 45), new(10, 30, 45), new(20, 20, 45)])
        {
            Splines = [new([0, 1, 2, 3], 3)],
            Arcs = [new(4, 5, 6)],
            PointSpaces = [default, default, default, default, WireSpace3d.World, WireSpace3d.World, WireSpace3d.World],
            References = [WireReference3d.FromPlanarCurve(sketch, new(SketchCurveKind2d.Segment, 0), frame)],
        }, relation);
    }

    [Test]
    public async Task Should_measure_to_the_full_circle_and_use_the_start_on_a_tie()
    {
        var nearEnd = Select(new(1, 0, 1), new(-11, 0, 0), null);
        await Assert.That(nearEnd.ArcEnd).IsEqualTo(WireEnd3d.End);
        await Assert.That(Select(new(1, 0, 1), new(-11, 0, 0), WireEnd3d.Start).ArcEnd).IsEqualTo(WireEnd3d.Start);
        var tie = SketchConstraintSolver.ResolveWireTangent(new([new(1, 0, 1), new(0, 4, 4), new(-1, 0, 1)])
        {
            Arcs = [new(0, 1, 2)],
            References = [WireReference3d.FromLine(new(0, 5, 0), new(0, 6, 0))],
        }, new(Kind.TangentArcToSegment, 0, 0) { SecondIsReference = true });
        await Assert.That(tie.ArcEnd).IsEqualTo(WireEnd3d.Start);

        static WireConstraint3d Select(Point3d a, Point3d b, WireEnd3d? explicitEnd) =>
            SketchConstraintSolver.ResolveWireTangent(new([a, new(0, 4, 4), b])
            {
                Arcs = [new(0, 1, 2)],
                References = [WireReference3d.FromCircle(new(Frame3d.Identity, 10))],
            }, new(Kind.TangentArcToArc, 0, 0) { SecondIsReference = true }, explicitEnd);
    }

    [Test]
    public async Task Should_freeze_the_selected_tip_of_a_control_spline_or_arc_but_keep_a_whole_line_in_plane()
    {
        var request = new WireSolveRequest3d([new(0, 0, 7), new(4, 2, -5), new(9, 0, 2)])
        {
            Arcs = [new(0, 1, 2)],
            Splines = [new([0, 1, 2], 2)],
            Segments = [new(0, 2)],
            References = [WireReference3d.FromModelPlane(new(new(0, 0, 3), new(0, 0, 1)))],
        };
        var relation = new WireConstraint3d(Kind.TangentArcToPlane, 0) { PlaneReference = 0 };
        var arc = SketchConstraintSolver.ResolveWireTangent(request, relation);
        var spline = SketchConstraintSolver.ResolveWireTangent(request, relation with { Kind = Kind.TangentSplineToPlane });
        var line = SketchConstraintSolver.ResolveWireTangent(request, relation with { Kind = Kind.TangentSegmentToPlane });
        var selected = SketchConstraintSolver.ResolveWireTangent(request, line, WireEnd3d.Start);
        await Assert.That(arc.ArcEnd).IsEqualTo(WireEnd3d.End);
        await Assert.That(spline.SegmentEnd).IsEqualTo(WireEnd3d.End);
        await Assert.That(line.Kind).IsEqualTo(Kind.TangentSegmentToPlane);
        await Assert.That(selected.Kind).IsEqualTo(Kind.TangentSegmentEndToPlane);
        await Assert.That(selected.SegmentEnd).IsEqualTo(WireEnd3d.Start);
    }
}
