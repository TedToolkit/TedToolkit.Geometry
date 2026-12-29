// SPDX-FileCopyrightText: Copyright (c) 2026 SolidCraft contributors
// SPDX-License-Identifier: Apache-2.0
// Replays engine/src/cmd/sketch_modify_tests.rs and sketch/src/freeform_offset/trim.rs.

namespace TedToolkit.Geometry.Sketch.Tests;

internal sealed class OffsetChainReplayParityTests
{
    // offset_leaves_out_a_short_line_its_neighbours_run_over
    [Test]
    [Arguments(0)]
    [Arguments(2)]
    [Arguments(4)]
    public async Task Should_allocate_only_the_surviving_copies_on_each_side_of_the_same_original_walk(int start)
    {
        var order = Chamfer(start);
        var built = Offset(order, 4.5, second: .3);
        var left = built.Sides[0];
        var right = built.Sides[1];
        await Assert.That(left.Distance).IsEqualTo(4.5);
        await Assert.That(right.Distance).IsEqualTo(-.3);
        await Assert.That(built.Walk.Length).IsEqualTo(5);
        await Assert.That(left.Outputs.Length).IsEqualTo(4);
        await Assert.That(right.Outputs.Length).IsEqualTo(5);
        await Assert.That(built.Geometry.Segments.Length).IsEqualTo(14);
        var originals = left.Chain!.Pieces.Select(piece => piece.Source.Index);
        await Assert.That(originals.SequenceEqual(order.Where(item => item.Curve.Index != 2).Select(item => item.Curve.Index))).IsTrue();
        await Assert.That(right.Chain!.Pieces.Any(piece => piece.Source.Index == 2)).IsTrue();
        await Assert.That(left.Outputs.All(item => item.Index is >= 5 and < 9)).IsTrue();
        await Assert.That(right.Outputs.All(item => item.Index is >= 9 and < 14)).IsTrue();
        Point2d[] corners = [new(4.5, 4.5), new(4.5, 43.5), new(57.5, 4.5), new(57.5, 43.5)];
        var points = built.Geometry.Points;
        var segments = built.Geometry.Segments;
        foreach (var expected in corners)
            await Assert.That(left.Outputs.Count(curve =>
                points[segments[curve.Index].Start].Position.DistanceTo(expected) < 1e-9)).IsEqualTo(1);
        await Assert.That(Offset(order, .3).Sides[0].Outputs.Length).IsEqualTo(5);
    }

    [Test]
    public async Task Should_refuse_both_sides_when_the_second_side_has_no_material_and_reject_revival_on_refresh()
    {
        var walk = Chamfer(0);
        var single = Offset(walk, 4.5);
        var accepted = single.Geometry;
        var chain = single.Sides[0].Chain!;
        var narrowed = Refresh(4);
        var revived = Refresh(.3);
        var intact = !revived.Succeeded && revived.Points.SequenceEqual(accepted.Points);
        await Assert.That(narrowed.Succeeded && intact).IsTrue();
        await Assert.That(TryPair(walk, -2, 30)).IsNull();

        SketchSolveResult2d Refresh(double value) => SketchConstraintSolver.SolveWithOffsetChains(
            new(accepted.Points.AsSpan()) { Segments = accepted.Segments.AsSpan() },
            [chain with { Distance = value }], previous: accepted);
    }

    // freeform_offset/trim.rs::line_arc_spline and a_chain_offset_keeps_lines_lines_and_arcs_arcs
    [Test]
    [Arguments(-1d)]
    [Arguments(1d)]
    public async Task Should_preserve_the_line_arc_and_spline_of_a_tangent_walk_with_source_order(double distance)
    {
        var built = Mixed(distance);
        var side = built.Sides.Single();
        var outputs = side.Outputs;
        await Assert.That(side.Chain).IsNull();
        await Assert.That(outputs.Count(item => item.Kind == SketchCurveKind2d.Segment)).IsEqualTo(1);
        await Assert.That(outputs.Count(item => item.Kind == SketchCurveKind2d.FitSpline)).IsEqualTo(1);
        var points = built.Geometry.Points;
        var arc = outputs.Where(id => id.Kind == SketchCurveKind2d.Arc).Select(id => built.Geometry.Arcs[id.Index])
            .Single(item => points[item.Center].Position.DistanceTo(new(20, 10)) < 1e-12);
        var line = built.Geometry.Segments[outputs.Single(id => id.Kind == SketchCurveKind2d.Segment).Index];
        await Assert.That(line.End).IsEqualTo(arc.Start);
        var center = points[arc.Center].Position;
        foreach (var i in new[] { arc.Start, arc.End })
            await Assert.That(points[i].Position.DistanceTo(center)).IsEqualTo(10 - distance).Within(1e-9);
        await Assert.That(points[line.Start].Position.Y).IsEqualTo(distance).Within(1e-9);
        await Assert.That(points[line.End].Position.Y).IsEqualTo(distance).Within(1e-9);
    }

    [Test]
    public async Task Should_run_the_complete_mixed_group_on_each_side_and_reject_an_invalid_direction_request()
    {
        var paired = Mixed(-1, symmetric: true);
        await Assert.That(paired.Sides[0].Distance).IsEqualTo(1d);
        await Assert.That(paired.Sides[1].Distance).IsEqualTo(-1d);
        await Assert.That(paired.Sides[0].Outputs.Intersect(paired.Sides[1].Outputs).Any()).IsFalse();
        await Assert.That(() => TryPair(Chamfer(0), 1, 2, symmetric: true)).Throws<ArgumentException>();
        await Assert.That(() => TryPair(Chamfer(0), 1, 2, token: new(true))).Throws<OperationCanceledException>();
    }

    private static SketchOffsetSource2d[] Chamfer(int first) => Enumerable.Range(0, 5)
        .Select(i => new SketchOffsetSource2d(new(SketchCurveKind2d.Segment, (first + i) % 5))).ToArray();

    private static SketchOffsetChainReplay2d Offset(SketchOffsetSource2d[] walk, double distance, double? second = null) =>
        TryPair(walk, distance, second) ?? throw new InvalidOperationException("The ordered corner was refused.");

    private static SketchOffsetChainReplay2d? TryPair(SketchOffsetSource2d[] order, double distance, double? second,
        bool symmetric = false, CancellationToken token = default)
    {
        SketchPoint2d[] points = [new(default, true), new(new(62, 0), true), new(new(62, 47.2), true),
            new(new(61.2, 48), true), new(new(0, 48), true)];
        SketchSegment2d[] lines = [new(0, 1), new(1, 2), new(2, 3), new(3, 4), new(4, 0)];
        SketchConstraintSolver.TryReplayOffsetChain(new(points) { Segments = lines }, order, distance, true, out var value,
            symmetric, second, token);
        return value;
    }

    private static SketchOffsetChainReplay2d Mixed(double distance, bool symmetric = false)
    {
        SketchOffsetSource2d[] order = [new(new(SketchCurveKind2d.Segment, 0)), new(new(SketchCurveKind2d.Arc, 0)),
            new(new(SketchCurveKind2d.FitSpline, 0))];
        SketchPoint2d[] points = [new(new(0, 0), true), new(new(20, 0), true), new(new(20, 10), true),
            new(new(30, 10), true), new(new(25, 25), true), new(new(5, 22), true)];
        var shape = new SketchSolveRequest2d(points)
        {
            Segments = new SketchSegment2d[] { new(0, 1) },
            Arcs = new SketchArc2d[] { new(2, 1, 3) },
            FitSplines = new SketchFitSpline2d[] { new([3, 4, 5, 0]) },
        };
        return SketchConstraintSolver.TryReplayOffsetChain(shape, order, distance, true, out var result, symmetric) ? result :
            throw new InvalidOperationException("The mixed analytic and fit-spline walk was refused.");
    }
}
