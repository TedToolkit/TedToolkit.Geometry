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
