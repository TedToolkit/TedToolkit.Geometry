// SPDX-FileCopyrightText: Copyright (c) 2026 SolidCraft contributors
// SPDX-License-Identifier: Apache-2.0
// Replays crates/engine/src/cmd/sketch_modify_tests.rs::offset_leaves_out_a_short_line_its_neighbours_run_over
// and solidcore/crates/cad-geom/src/sketch.rs::a_line_copy_lies_to_the_left_and_a_run_over_copy_runs_back.

using System.Collections.Immutable;

namespace TedToolkit.Geometry.Sketch.Tests;

internal sealed class SketchShortLineOffsetParityTests
{
    [Test]
    [Arguments(0)]
    [Arguments(2)]
    [Arguments(3)]
    public async Task Should_omit_only_the_chamfer_on_the_inside_even_when_the_walk_starts_or_ends_there(int first)
    {
        var (points, segments) = Rectangle();
        var order = Enumerable.Range(0, 5).Select(i => new SketchOffsetSource2d(Line((i + first) % 5))).ToArray();
        var keep = Reduce(points, segments, order, 4.5, true);
        await Assert.That(keep.SequenceEqual(order.Where(item => item.Curve.Index != 2))).IsTrue();
        await Assert.That(Reduce(points, segments, order, .3, true).SequenceEqual(order)).IsTrue();
        await Assert.That(Reduce(points, segments, order, -4.5, true).SequenceEqual(order)).IsTrue();
        await Assert.That(Reduce(points, segments, order, 30, true).IsEmpty).IsTrue();
        var reverse = order.Reverse().Select(item => item with { Forward = false }).ToArray();
        await Assert.That(Reduce(points, segments, reverse, -4.5, true).SequenceEqual(
            reverse.Where(item => item.Curve.Index != 2))).IsTrue();
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_keep_the_four_existing_outputs_until_the_chamfer_fits_again(bool reverseCut)
    {
        var (points, segments) = Rectangle();
        if (reverseCut)
            segments[2] = new(3, 2);
        SketchOffsetSource2d[] order = [new(Line(0)), new(Line(1)), new(Line(2), !reverseCut), new(Line(3)), new(Line(4))];
        var keep = Reduce(points, segments, order, 4.5, true);
        await Assert.That(keep.Length).IsEqualTo(4);
        var outputs = keep.Select((item, index) => new SketchOffsetChainPiece2d(item.Curve, Line(index + 5), item.Forward)).ToImmutableArray();
        var chain = new SketchOffsetChain2d(outputs, 4.5, Closed: true);
        var start = SketchConstraintSolver.SolveWithOffsetChains(new(points) { Segments = segments }, [chain]);
        await Assert.That(start.Succeeded).IsTrue();
        Point2d[] expected = [new(4.5, 4.5), new(57.5, 4.5), new(57.5, 43.5), new(4.5, 43.5)];
        for (var i = 0; i < 4; i++)
            await Assert.That(start.Points[5 + i].Position.DistanceTo(expected[i])).IsLessThan(1e-9);

        // sketch_modify_tests.rs moves l1.start down by 2. Replay the horizontal
        // side after the drag, keeping the four original output addresses.
        var moved = start.Points.ToArray();
        moved[0] = new(new(0, -2), true);
        moved[1] = new(new(62, -2), true);
        var dragged = SketchConstraintSolver.SolveWithOffsetChains(new(moved) { Segments = segments }, [chain], previous: start);
        await Assert.That(dragged.Succeeded).IsTrue();
        await Assert.That(dragged.Points[5].Position.DistanceTo(new(4.5, 2.5))).IsLessThan(1e-9);
        await Assert.That(dragged.Points[6].Position.DistanceTo(new(57.5, 2.5))).IsLessThan(1e-9);

        // A fresh .3 outline includes the cut. Editing the four-copy association
        // to that distance would cross outside the cut, so the 4.5 pose survives.
        var rejected = SketchConstraintSolver.SolveWithOffsetChains(new(dragged.Points.AsSpan()) { Segments = segments },
            [chain with { Distance = .3 }], previous: dragged);
        await Assert.That(rejected.Succeeded).IsFalse();
        await Assert.That(rejected.FailingOffsets.Single()).IsEqualTo(Line(6));
        await Assert.That(rejected.Points.SequenceEqual(dragged.Points)).IsTrue();
        await Assert.That(rejected.Segments.SequenceEqual(dragged.Segments)).IsTrue();
        await Assert.That(rejected.Points[7].Position.DistanceTo(new(57.5, 43.5))).IsLessThan(1e-9);

        var after = SketchConstraintSolver.SolveWithOffsetChains(new(start.Points.AsSpan()) { Segments = segments },
            [chain with { Distance = 4 }], previous: start);
        await Assert.That(after.Succeeded).IsTrue();
        await Assert.That(after.Points[7].Position.DistanceTo(new(58, 44))).IsLessThan(1e-9);
        var refused = SketchConstraintSolver.SolveWithOffsetChains(new(after.Points.AsSpan()) { Segments = segments },
            [chain with { Distance = .3 }], previous: after);
        await Assert.That(refused.Succeeded).IsFalse();
        await Assert.That(refused.FailingOffsets.Single()).IsEqualTo(Line(6));
        await Assert.That(refused.Points.SequenceEqual(after.Points)).IsTrue();
        await Assert.That(refused.Segments.SequenceEqual(after.Segments)).IsTrue();

        var taller = after.Points.ToArray();
        taller[2] = new(new(62, 38), true);
        taller[3] = new(new(52, 48), true);
        var longer = SketchConstraintSolver.SolveWithOffsetChains(new(taller) { Segments = segments }, [chain], previous: after);
        await Assert.That(longer.Succeeded).IsFalse();
        await Assert.That(longer.FailingOffsets.Single()).IsEqualTo(Line(6));
        await Assert.That(longer.Points.SequenceEqual(after.Points)).IsTrue();
    }

    [Test]
    public async Task Should_reconsider_each_joint_after_a_drop_and_never_erase_an_open_end()
    {
        // Two chamfers on one wall. Only the first is removed on
        // the first pass. The next pass must revisit the renumbered second one.
        Point2d[] polygon = [new(0, 0), new(20, 0), new(20, 19), new(19, 20), new(1, 20), new(0, 19)];
        var points = polygon.Select(point => new SketchPoint2d(point, true)).ToArray();
        var segments = Enumerable.Range(0, 6).Select(i => new SketchSegment2d(i, (i + 1) % 6)).ToArray();
        var order = Enumerable.Range(0, 6).Select(i => new SketchOffsetSource2d(Line(i))).ToArray();
        var reduced = Reduce(points, segments, order, 3, true);
        await Assert.That(reduced.Select(item => item.Curve.Index).SequenceEqual([0, 1, 3, 5])).IsTrue();
        var open = Reduce(points, segments, order[1..4], 3, false);
        await Assert.That(open.Select(item => item.Curve.Index).SequenceEqual([1, 3])).IsTrue();
        await Assert.That(Reduce(points, segments, order[2..5], 3, false).Length).IsEqualTo(3);

        // Two adjacent overruns cannot authorize one another's removal.
        SketchPoint2d[] path = [new(new(-4, 0)), new(new(0, 0)), new(new(1, 1)), new(new(1, 2)), new(new(0, 3))];
        SketchSegment2d[] steps = [new(0, 1), new(1, 2), new(2, 3), new(3, 4)];
        await Assert.That(Reduce(path, steps, order[..4], 3, false).IsEmpty).IsTrue();
    }

    [Test]
    public async Task Should_keep_the_drawn_gap_guard_local_to_segments_with_both_matching_ends()
    {
        var (points, segments) = Rectangle();
        segments[2] = new(0, 2);
        var chain = new SketchOffsetChain2d([new(Line(0), Line(5)), new(Line(1), Line(6)),
            new(Line(3), Line(7)), new(Line(4), Line(8))], .3, Closed: true);
        var result = SketchConstraintSolver.SolveWithOffsetChains(new(points) { Segments = segments }, [chain]);
        await Assert.That(result.Succeeded).IsTrue();
        await Assert.That(result.Points[7].Position.DistanceTo(new(61.7, 47.7))).IsLessThan(1e-9);
    }

    [Test]
    public async Task Should_refuse_bad_inputs_and_observe_cancellation_before_evaluating_the_walk()
    {
        var (points, segments) = Rectangle();
        SketchOffsetSource2d[] chain = [new(Line(0)), new(Line(1))];
        await Assert.That(() => Reduce(points, segments, chain, 0, false)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => Reduce(points, segments, chain, 1, true)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => Reduce(points, segments, [chain[0], chain[0]], 1, false)).Throws<ArgumentException>();
        await Assert.That(() => Reduce(points, segments, [chain[0], new(Line(10))], 1, false)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => Reduce(points, segments, chain, 1, false, new(true))).Throws<OperationCanceledException>();
    }

    private static ImmutableArray<SketchOffsetSource2d> Reduce(SketchPoint2d[] points, SketchSegment2d[] segments,
        SketchOffsetSource2d[] order, double distance, bool closed, CancellationToken cancellationToken = default)
    {
        var accepted = SketchConstraintSolver.TryReduceOffsetChain(new(points) { Segments = segments }, order, distance, closed,
            out var kept, cancellationToken);
        return accepted ? kept : [];
    }

    private static (SketchPoint2d[], SketchSegment2d[]) Rectangle()
    {
        SketchPoint2d[] points = [new(default, true), new(new(62, 0), true), new(new(62, 47.2), true),
            new(new(61.2, 48), true), new(new(0, 48), true), new(new(4, 4)), new(new(58, 4)), new(new(58, 44)), new(new(4, 44))];
        SketchSegment2d[] segments = [new(0, 1), new(1, 2), new(2, 3), new(3, 4), new(4, 0), new(5, 6), new(6, 7), new(7, 8), new(8, 5)];
        return (points, segments);
    }

    private static SketchCurveRef2d Line(int index) => new(SketchCurveKind2d.Segment, index);
}
