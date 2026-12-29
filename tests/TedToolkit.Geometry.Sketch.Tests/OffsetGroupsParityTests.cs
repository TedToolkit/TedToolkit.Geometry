// SPDX-FileCopyrightText: Copyright (c) 2026 SolidCraft contributors
// SPDX-License-Identifier: Apache-2.0
// Replays engine/src/cmd/sketch_modify_tests.rs on one immutable sketch snapshot.

namespace TedToolkit.Geometry.Sketch.Tests;

internal sealed class OffsetGroupsParityTests
{
    private static SketchCurveRef2d Line(int index) => new(SketchCurveKind2d.Segment, index);
    private static readonly SketchCurveRef2d Circle = new(SketchCurveKind2d.Circle, 0);

    // offset_driver_later_groups_never_walk_outputs_created_by_earlier_groups
    [Test]
    public async Task Should_keep_the_first_copy_out_of_the_next_group_even_when_it_meets_the_second_source()
    {
        var result = Touch();
        await Assert.That(result.Groups.Length).IsEqualTo(2);
        await Assert.That(result.Geometry.Segments.Length).IsEqualTo(4);
        var a = result.Groups[0];
        var b = result.Groups[1];
        await Assert.That(a.Selection.Sources.Single().Curve).IsEqualTo(Line(0));
        await Assert.That(b.Selection.Sources.Single().Curve).IsEqualTo(Line(1));
        await Assert.That(a.Sides.Single().Outputs.Single()).IsEqualTo(Line(2));
        await Assert.That(b.Sides.Single().Outputs.Single()).IsEqualTo(Line(3));
        var pose = result.Geometry;
        var end = pose.Points[pose.Segments[2].End].Position;
        var next = pose.Points[pose.Segments[3].Start].Position;
        await Assert.That(end.DistanceTo(new(10, 2))).IsLessThan(1e-9);
        await Assert.That(next.DistanceTo(new(10, 4))).IsLessThan(1e-9);
    }

    [Test]
    public async Task Should_consume_a_closed_groups_stray_and_replay_a_construction_diagonal_on_its_own()
    {
        var command = Rectangle();
        var outline = command.Groups[0];
        var brace = command.Groups[1];
        await Assert.That(command.Groups.Length).IsEqualTo(2);
        await Assert.That(outline.Selection.Closed).IsTrue();
        await Assert.That(outline.Selection.Strays.Single()).IsEqualTo(Line(4));
        await Assert.That(outline.Sides[0].Outputs.Length).IsEqualTo(4);
        await Assert.That(brace.Selection.Sources.Single().Curve).IsEqualTo(Line(5));
        await Assert.That(brace.Selection.Remaining.IsEmpty).IsTrue();
        await Assert.That(brace.Sides.Single().Outputs.Single()).IsEqualTo(Line(10));
    }

    [Test]
    public async Task Should_publish_a_single_pose_only_when_both_sides_of_the_last_ring_fit()
    {
        var accepted = Ring(1)!;
        var sides = accepted.Groups[1].Sides;
        await Assert.That(accepted.Geometry.Segments.Length).IsEqualTo(3);
        await Assert.That(sides[0].Distance).IsEqualTo(-2d);
        await Assert.That(sides[1].Distance).IsEqualTo(1d);
        await Assert.That(accepted.Geometry.Circles[sides[0].Outputs[0].Index].Radius).IsEqualTo(4d).Within(1e-9);
        await Assert.That(accepted.Geometry.Circles[sides[1].Outputs[0].Index].Radius).IsEqualTo(1d).Within(1e-9);
        await Assert.That(Ring(3)).IsNull();
        await Assert.That(() => Ring(1, new(true))).Throws<OperationCanceledException>();
    }

    [Test]
    public async Task Should_fit_a_single_unconnected_spline_as_a_linked_output_in_the_common_pose()
    {
        var generated = Spline();
        var curve = generated.Groups[1].Sides.Single().Outputs.Single();
        await Assert.That(curve.Kind).IsEqualTo(SketchCurveKind2d.FitSpline);
        await Assert.That(curve.Index).IsEqualTo(1);
        var pose = generated.Geometry;
        var ends = pose.FitSplines[1].Points;
        await Assert.That(pose.Points[ends[0]].Position.DistanceTo(new(0, 6))).IsLessThan(1e-6);
        await Assert.That(pose.Points[ends[^1]].Position.DistanceTo(new(30, 6))).IsLessThan(1e-6);
    }

    // offset_instances_stack_one_behind_another_at_the_same_distance
    [Test]
    [Arguments(5d)]
    [Arguments(8d)]
    public async Task Should_drive_three_successive_rectangle_rings_from_the_actual_previous_outputs(double pitch)
    {
        var command = Box(-pitch, 3, out var failed)!;
        await Assert.That(failed).IsEqualTo(0);
        await Assert.That(command.Geometry.Segments.Length).IsEqualTo(16);
        for (var i = 0; i < 3; i++)
        {
            var rung = command.Rungs[i];
            await Assert.That(rung.Instance).IsEqualTo(i + 1);
            await Assert.That(rung.Driver).IsEqualTo(1);
            await Assert.That(rung.Selection.Sources[0].Curve).IsEqualTo(Line(4 * i));
            var offset = pitch * (i + 1);
            await Assert.That(Corner(command, i).DistanceTo(new(-offset, -offset))).IsLessThan(1e-8);
        }
    }

    [Test]
    public async Task Should_keep_instance_then_side_order_and_separate_the_independent_drivers()
    {
        var symmetric = Box(-5, 2, out _, symmetric: true)!;
        var pair = Box(-5, 2, out _, second: 2)!;
        await Assert.That(symmetric.Rungs.Select(rung => rung.Instance).SequenceEqual([1, 1, 2, 2])).IsTrue();
        await Assert.That(symmetric.Rungs.All(rung => rung.Driver == 1)).IsTrue();
        await Assert.That(pair.Rungs.Select(rung => rung.Driver).SequenceEqual([1, 2, 1, 2])).IsTrue();
        await Assert.That(Corner(symmetric, 2).DistanceTo(new(10, 10))).IsLessThan(1e-8);
        await Assert.That(Corner(symmetric, 3).DistanceTo(new(-10, -10))).IsLessThan(1e-8);
        await Assert.That(Corner(pair, 2).DistanceTo(new(-10, -10))).IsLessThan(1e-8);
        await Assert.That(Corner(pair, 3).DistanceTo(new(4, 4))).IsLessThan(1e-8);
    }

    [Test]
    public async Task Should_refuse_the_whole_ladder_at_the_first_collapsed_rectangle_ring_or_circle()
    {
        var box = Box(5, 3, out var third);
        await Assert.That(box).IsNull();
        await Assert.That(third).IsEqualTo(3);
        var rings = Concentric(3, out _)!;
        var radii = rings.Rungs.Select(rung => rings.Geometry.Circles[rung.Side.Outputs[0].Index].Radius);
        await Assert.That(radii.SequenceEqual([7d, 4d, 1d])).IsTrue();
        var missing = Concentric(4, out var fourth);
        await Assert.That(missing).IsNull();
        await Assert.That(fourth).IsEqualTo(4);
        await Assert.That(() => Concentric(0, out _)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => Concentric(101, out _)).Throws<ArgumentOutOfRangeException>();
    }

    [Test]
    public async Task Should_stop_the_inward_slot_before_a_late_arc_step_can_turn_back_over_a_previous_copy()
    {
        var slot = Slot(2, out _)!;
        var pose = slot.Geometry;
        for (var i = 0; i < 2; i++)
        {
            var arc = pose.Arcs[slot.Rungs[i].Side.Outputs[0].Index];
            var radius = pose.Points[arc.Start].Position.DistanceTo(pose.Points[arc.Center].Position);
            await Assert.That(radius).IsEqualTo(3d - 2 * i).Within(1e-8);
        }
        var refused = Slot(3, out var third);
        await Assert.That(refused).IsNull();
        await Assert.That(third).IsEqualTo(3);
    }

    [Test]
    public async Task Should_propagate_infinite_construction_only_from_all_infinite_sources_on_each_instance()
    {
        var both = Guides(true);
        var mixed = Guides(false);
        await Assert.That(both.Rungs.Length).IsEqualTo(2);
        foreach (var rung in both.Rungs)
        {
            await Assert.That(rung.Infinite.Length).IsEqualTo(2);
            await Assert.That(rung.Infinite.SequenceEqual(rung.Side.Outputs)).IsTrue();
            await Assert.That(rung.Construction.SequenceEqual(rung.Infinite)).IsTrue();
        }
        await Assert.That(mixed.Rungs.All(item => item.Infinite.IsEmpty && item.Construction.IsEmpty)).IsTrue();
    }

    [Test]
    public async Task Should_follow_a_clockwise_first_copy_when_its_stored_arc_is_walked_the_other_way_on_the_next_rung()
    {
        var command = Clockwise();
        var pose = command.Geometry;
        await Assert.That(command.Rungs[0].Selection.Sources[0].Forward).IsFalse();
        // On the second walk the backward leg inserts the line before the seed arc.
        var lead = command.Rungs[0].Side.Outputs[0];
        var second = command.Rungs[1];
        await Assert.That(second.Selection.Sources[0].Curve.Kind).IsEqualTo(SketchCurveKind2d.Segment);
        await Assert.That(second.Selection.Sources.Single(item => item.Curve == lead).Forward).IsTrue();
        await Assert.That(command.Rungs[1].Side.Distance).IsEqualTo(-2d);
        var arc = pose.Arcs[second.Side.Chain!.Pieces.Single(item => item.Source == lead).Output.Index];
        var radius = pose.Points[arc.Start].Position.DistanceTo(pose.Points[arc.Center].Position);
        await Assert.That(radius).IsEqualTo(14d).Within(1e-8);
    }

    [Test]
    public async Task Should_use_the_first_sides_surviving_sources_to_classify_both_copies_of_the_chamfer()
    {
        var command = ChamferGuides();
        await Assert.That(command.Rungs[0].Infinite.Length).IsEqualTo(4);
        await Assert.That(command.Rungs[1].Infinite.Length).IsEqualTo(5);
        await Assert.That(command.Rungs.All(item => item.Construction.SequenceEqual(item.Side.Outputs))).IsTrue();
    }

    private static SketchOffsetLadder2d Clockwise()
    {
        SketchPoint2d[] points = [new(default, true), new(new(10, 0), true), new(new(0, 10), true), new(new(10, -10), true)];
        SketchSegment2d[] lines = [new(1, 3)];
        SketchArc2d[] arcs = [new(0, 1, 2)];
        return SketchConstraintSolver.TryReplayOffsetLadder(new(points) { Segments = lines, Arcs = arcs }, [Line(0)],
            [Line(0), new(SketchCurveKind2d.Arc, 0)], 2, 2, out var result, out _) ? result :
            throw new InvalidOperationException("The reversed lead arc was refused.");
    }

    private static SketchOffsetLadder2d ChamferGuides()
    {
        SketchPoint2d[] points = [new(default, true), new(new(62, 0), true), new(new(62, 47.2), true),
            new(new(61.2, 48), true), new(new(0, 48), true)];
        SketchSegment2d[] lines = [new(0, 1), new(1, 2), new(2, 3), new(3, 4), new(4, 0)];
        SketchCurveRef2d[] picks = [Line(0), Line(1), Line(2), Line(3), Line(4)];
        return SketchConstraintSolver.TryReplayOffsetLadder(new(points) { Segments = lines }, picks, picks, 4.5, 1,
            out var result, out _, followChain: false, secondDistance: .3, infinite: [Line(0), Line(1), Line(3), Line(4)])
            ? result : throw new InvalidOperationException("The guide corner replay was refused.");
    }

    // sketch_modify.rs::offset_beyond guards a ring and an analytic arc.
    // For an ellipse copy the normal samples can fold past the centre.
    [Test]
    public async Task Should_choose_the_nearer_sampled_copy_of_a_fitted_ellipse_after_stepping_across_its_centre()
    {
        var accepted = EllipseProbe(2, 1, out _)!;
        var first = accepted.Rungs[0].Side.Outputs.Single();
        await Assert.That(first.Kind).IsEqualTo(SketchCurveKind2d.FitSpline);
        var fit = accepted.Geometry.FitSplines[first.Index];
        await Assert.That(accepted.Geometry.Points[fit.Points[0]].Position.DistanceTo(default)).IsEqualTo(.5d).Within(.002);

        // The beyond point and the positive sampled copy both lie at
        // radius 1.5 on the far side. A negative step gives radius 2.5.
        // Sampling selects +2, then the exact offset refuses the fold.
        await Assert.That(EllipseProbe(2, 2, out var failed)).IsNull();
        await Assert.That(failed).IsEqualTo(2);
        var outside = OutwardControl(accepted, first);
        await Assert.That(outside).IsEqualTo(2.5d).Within(.01);
    }

    [Test]
    [Arguments(.5, 1.5)]
    [Arguments(-2d, 6.5)]
    public async Task Should_certify_the_next_fitted_ring_when_the_selected_normal_stays_regular(double distance, double expected)
    {
        var accepted = EllipseProbe(distance, 2, out var failed)!;
        await Assert.That(failed).IsEqualTo(0);
        var second = accepted.Rungs[1];
        await Assert.That(second.Selection.Sources.Single().Curve).IsEqualTo(accepted.Rungs[0].Side.Outputs.Single());
        await Assert.That(second.Side.Distance).IsEqualTo(distance);
        var pose = accepted.Geometry;
        var spline = pose.FitSplines[second.Side.Outputs.Single().Index];
        await Assert.That(pose.Points[spline.Points[0]].Position.DistanceTo(default)).IsEqualTo(expected).Within(.01);
    }

    private static double OutwardControl(SketchOffsetLadder2d command, SketchCurveRef2d first)
    {
        var pose = command.Geometry;
        var request = new SketchSolveRequest2d(pose.Points.AsSpan())
        {
            FitSplines = pose.FitSplines.AsSpan(), Ellipses = pose.Ellipses.AsSpan(),
        };
        var offset = new SketchFreeformOffset2d(new(first));
        if (!offset.TryBuild(request, -2, out var linked))
            throw new InvalidOperationException("The outward control was refused.");
        var applied = linked.SolveAttachments(request);
        if (!applied.Succeeded)
            throw new InvalidOperationException("The outward fit could not be attached.");
        return applied.Points[linked.Nodes[0]].Position.DistanceTo(default);
    }

    [Test]
    public async Task Should_measure_both_signed_sides_of_a_mixed_chain_from_the_first_output_fitted_run()
    {
        var command = MixedProbe();
        var sides = command.Rungs;
        await Assert.That(sides.Length).IsEqualTo(4);
        var geometry = command.Geometry;
        for (var i = 2; i < 4; i++)
        {
            await Assert.That(sides[i].Selection.Sources[0].Curve).IsEqualTo(sides[i - 2].Side.Outputs[0]);
            var first = sides[i].Side.Outputs[0];
            await Assert.That(first.Kind).IsEqualTo(SketchCurveKind2d.FitSpline);
            var node = geometry.FitSplines[first.Index].Points[0];
            await Assert.That(geometry.Points[node].Position.Y).IsEqualTo(i == 2 ? 7d : 3d).Within(1e-6);
        }
    }

    private static SketchOffsetLadder2d? EllipseProbe(double distance, int instances, out int failed)
    {
        SketchPoint2d[] points = [new(default, true), new(new(2.5, 0), true)];
        SketchEllipse2d[] ellipses = [new(0, 1, 2.5, true)];
        SketchCurveRef2d[] source = [new(SketchCurveKind2d.Ellipse, 0)];
        SketchConstraintSolver.TryReplayOffsetLadder(new(points) { Ellipses = ellipses }, source, source, distance, instances,
            out var command, out failed);
        return command;
    }

    private static SketchOffsetLadder2d MixedProbe()
    {
        SketchPoint2d[] points = [new(new(0, 5), true), new(new(10, 5), true), new(new(20, 5), true),
            new(new(30, 5), true), new(new(40, 5), true)];
        SketchSegment2d[] lines = [new(3, 4)];
        SketchFitSpline2d[] fits = [new([0, 1, 2, 3])];
        var seed = new SketchCurveRef2d(SketchCurveKind2d.FitSpline, 0);
        return SketchConstraintSolver.TryReplayOffsetLadder(new(points) { Segments = lines, FitSplines = fits },
            [seed], [seed, Line(0)], 1, 2, out var result, out _, symmetric: true)
            ? result : throw new InvalidOperationException("The mixed fitted lead was refused.");
    }

    private static Point2d Corner(SketchOffsetLadder2d command, int side)
    {
        var curve = command.Rungs[side].Side.Outputs[0];
        return command.Geometry.Points[command.Geometry.Segments[curve.Index].Start].Position;
    }

    private static SketchOffsetLadder2d? Box(double distance, int count, out int failed, bool symmetric = false, double? second = null)
    {
        SketchPoint2d[] points = [new(default, true), new(new(40, 0), true), new(new(40, 30), true), new(new(0, 30), true)];
        SketchSegment2d[] lines = [new(0, 1), new(1, 2), new(2, 3), new(3, 0)];
        SketchConstraintSolver.TryReplayOffsetLadder(new(points) { Segments = lines }, [Line(0)],
            [Line(0), Line(1), Line(2), Line(3)], distance, count, out var result, out failed, symmetric: symmetric,
            secondDistance: second);
        return result;
    }

    private static SketchOffsetLadder2d? Slot(int count, out int failed)
    {
        SketchPoint2d[] points = [new(new(-10, -5), true), new(new(10, -5), true), new(new(10, 5), true),
            new(new(-10, 5), true), new(new(10, 0), true), new(new(-10, 0), true)];
        SketchSegment2d[] lines = [new(0, 1), new(2, 3)];
        SketchArc2d[] arcs = [new(4, 1, 2), new(5, 3, 0)];
        var right = new SketchCurveRef2d(SketchCurveKind2d.Arc, 0);
        SketchConstraintSolver.TryReplayOffsetLadder(new(points) { Segments = lines, Arcs = arcs }, [right],
            [Line(0), right, Line(1), new(SketchCurveKind2d.Arc, 1)], 2, count, out var result, out failed);
        return result;
    }

    private static SketchOffsetLadder2d? Concentric(int count, out int failed)
    {
        SketchPoint2d[] points = [new(default, true)];
        SketchCircle2d[] circles = [new(0, 10, true)];
        SketchConstraintSolver.TryReplayOffsetLadder(new(points) { Circles = circles }, [Circle], [Circle], 3, count,
            out var result, out failed);
        return result;
    }

    private static SketchOffsetLadder2d Guides(bool both)
    {
        SketchPoint2d[] points = [new(default, true), new(new(10, 0), true), new(new(10, 10), true)];
        SketchSegment2d[] lines = [new(0, 1), new(1, 2)];
        SketchCurveRef2d[] picks = [Line(0), Line(1)];
        SketchCurveRef2d[] infinite = both ? picks : [Line(0)];
        return SketchConstraintSolver.TryReplayOffsetLadder(new(points) { Segments = lines }, picks, picks, 1, 2, out var result,
            out _, followChain: false, infinite: infinite) ? result : throw new InvalidOperationException("The guide replay failed.");
    }

    private static SketchOffsetGroups2d Touch()
    {
        SketchPoint2d[] points = [new(default, true), new(new(10, 0), true), new(new(10, 2), true), new(new(20, 2), true)];
        SketchSegment2d[] lines = [new(0, 1), new(2, 3)];
        SketchCurveRef2d[] picks = [Line(0), Line(1)];
        return Offset(new(points) { Segments = lines }, picks, picks, 2);
    }

    private static SketchOffsetGroups2d Rectangle()
    {
        SketchPoint2d[] points = [new(new(-10, 0), true), new(new(-10, -20), true), new(new(10, -20), true),
            new(new(10, 0), true), new(new(0, 10), true)];
        SketchSegment2d[] lines = [new(3, 0), new(2, 3), new(1, 2), new(0, 1), new(0, 4), new(0, 2)];
        return Offset(new(points) { Segments = lines }, [Line(3), Line(0), Line(4), Line(5)],
            [Line(0), Line(1), Line(2), Line(3), Line(4), Line(5)], 1, [Line(5)]);
    }

    private static SketchOffsetGroups2d? Ring(double second, CancellationToken token = default)
    {
        SketchPoint2d[] points = [new(default, true), new(new(10, 0), true), new(new(30, 0), true)];
        SketchSegment2d[] lines = [new(0, 1)];
        SketchCircle2d[] circles = [new(2, 2, true)];
        SketchCurveRef2d[] picks = [Line(0), Circle];
        SketchConstraintSolver.TryReplayOffsetGroups(new(points) { Segments = lines, Circles = circles }, picks, picks,
            -2, out var accepted, secondDistance: second, cancellationToken: token);
        return accepted;
    }

    private static SketchOffsetGroups2d Spline()
    {
        SketchPoint2d[] points = [new(default, true), new(new(10, 0), true), new(new(0, 5), true), new(new(10, 5), true),
            new(new(20, 5), true), new(new(30, 5), true)];
        SketchSegment2d[] lines = [new(0, 1)];
        SketchFitSpline2d[] fits = [new([2, 3, 4, 5])];
        SketchCurveRef2d[] picks = [Line(0), new(SketchCurveKind2d.FitSpline, 0)];
        return Offset(new(points) { Segments = lines, FitSplines = fits }, picks, picks, 1);
    }

    private static SketchOffsetGroups2d Offset(SketchSolveRequest2d request, SketchCurveRef2d[] picks,
        SketchCurveRef2d[] pool, double distance, ReadOnlySpan<SketchCurveRef2d> construction = default) =>
        SketchConstraintSolver.TryReplayOffsetGroups(request, picks, pool, distance, out var result, construction: construction)
            ? result : throw new InvalidOperationException("The offset groups were refused.");
}
