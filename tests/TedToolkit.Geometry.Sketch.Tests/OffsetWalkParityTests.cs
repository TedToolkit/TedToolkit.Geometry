// SPDX-FileCopyrightText: Copyright (c) 2026 SolidCraft contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the arch, endpoint join and chamfer walks of engine/src/cmd/sketch_modify_tests.rs.

namespace TedToolkit.Geometry.Sketch.Tests;

internal sealed class OffsetWalkParityTests
{
    private static SketchCurveRef2d Line(int index) => new(SketchCurveKind2d.Segment, index);
    private static readonly SketchCurveRef2d Cap = new(SketchCurveKind2d.Arc, 0);

    [Test]
    public async Task Should_follow_the_first_picked_closure_of_the_arch_and_keep_disconnected_picks_for_the_next_walk()
    {
        var top = Line(0);
        var right = Line(1);
        var bottom = Line(2);
        var left = Line(3);
        var brace = Line(4);
        var apart = Line(5);
        var open = Arch([left]);
        await Assert.That(open.Closed).IsFalse();
        await Assert.That(open.Sources.Select(item => item.Curve).SequenceEqual([left, bottom, right])).IsTrue();
        await Assert.That(Arch([Cap]).Sources.Single().Curve).IsEqualTo(Cap);
        await Assert.That(Arch([top]).Sources.Single().Curve).IsEqualTo(top);

        var rectangle = Arch([left, top, Cap, brace, apart]);
        var outline = Arch([Cap, right, top]);
        await Assert.That(rectangle.Closed && outline.Closed).IsTrue();
        await Assert.That(rectangle.Sources.Select(item => item.Curve).SequenceEqual([left, bottom, right, top])).IsTrue();
        await Assert.That(rectangle.Strays.Single()).IsEqualTo(Cap);
        await Assert.That(rectangle.Remaining.SequenceEqual([brace, apart])).IsTrue();
        await Assert.That(outline.Sources.Select(item => item.Curve).SequenceEqual([left, bottom, right, Cap])).IsTrue();
        await Assert.That(outline.Strays.Single()).IsEqualTo(top);
        await Assert.That(Arch([left, top], follow: false).Sources.Length).IsEqualTo(2);
    }

    [Test]
    [Arguments(.0001, true)]
    [Arguments(.00010001, false)]
    [Arguments(.00006, true)]
    public async Task Should_test_the_inclusive_endpoint_distance_across_cell_boundaries_without_snapping_the_source(double gap, bool joins)
    {
        var chain = Pair(gap, false);
        await Assert.That(chain.Closed).IsEqualTo(joins);
        // Without the near join, the unpicked spur is the only continuation.
        var count = joins ? 3 : 4;
        await Assert.That(chain.Sources.Length).IsEqualTo(count);
    }

    [Test]
    public async Task Should_follow_transitive_joint_constraints_and_reverse_the_backward_leg()
    {
        var chain = Pair(.1, true);
        await Assert.That(chain.Closed).IsTrue();
        await Assert.That(chain.Sources.Contains(new SketchOffsetSource2d(Line(1), false))).IsTrue();
    }

    [Test]
    public async Task Should_walk_a_whole_chamfer_from_the_omitted_line_and_replay_both_sides_against_the_frozen_pool()
    {
        var result = Chamfer();
        await Assert.That(result.Sides[0].Chain!.Pieces.Length).IsEqualTo(4);
        await Assert.That(result.Sides[1].Chain!.Pieces.Length).IsEqualTo(5);
        await Assert.That(result.Walk[0].Curve).IsEqualTo(Line(2));
        await Assert.That(result.Walk.Count(item => !item.Forward)).IsEqualTo(2);
        await Assert.That(result.Geometry.Segments.Length).IsEqualTo(14);
    }

    private static SketchOffsetWalk2d Arch(SketchCurveRef2d[] picks, bool follow = true)
    {
        SketchPoint2d[] points = [new(new(-10, 0)), new(new(-10, -20)), new(new(10, -20)), new(new(10, 0)),
            new(new(0, (6.2 * 6.2 - 100) / 12.4)), new(new(30, 0)), new(new(50, 0))];
        SketchSegment2d[] segments = [new(3, 0), new(2, 3), new(1, 2), new(0, 1), new(0, 2), new(5, 6)];
        SketchArc2d[] arcs = [new(4, 3, 0)];
        return SketchConstraintSolver.SelectOffsetWalk(new(points) { Segments = segments, Arcs = arcs },
            picks, [Line(0), Line(1), Line(2), Line(3), Cap, Line(4), Line(5)], follow, [Line(4)]);
    }

    private static SketchOffsetWalk2d Pair(double gap, bool tie)
    {
        SketchPoint2d[] points = [new(new(-1, -1)), new(default), new(new(1, -1)), new(new(gap, 0)), new(new(0, 1)),
            new(new(5, 5))];
        SketchSegment2d[] lines = [new(0, 1), new(2, 3), new(2, 0), new(1, 4)];
        PointConstraint2d[] pins = tie ? [new(PointConstraintKind.Coincident, 1, 5), new(PointConstraintKind.Coincident, 3, 5)] : [];
        return SketchConstraintSolver.SelectOffsetWalk(new(points) { Segments = lines, PointConstraints = pins },
            [Line(0), Line(1)], [Line(0), Line(1), Line(2), Line(3)]);
    }

    private static SketchOffsetChainReplay2d Chamfer()
    {
        SketchPoint2d[] points = [new(default, true), new(new(62, 0), true), new(new(62, 47.2), true),
            new(new(61.2, 48), true), new(new(0, 48), true)];
        SketchSegment2d[] lines = [new(1, 0), new(1, 2), new(2, 3), new(4, 3), new(4, 0)];
        var pose = new SketchSolveRequest2d(points) { Segments = lines };
        var walk = SketchConstraintSolver.SelectOffsetWalk(pose, [Line(2)], [Line(0), Line(1), Line(2), Line(3), Line(4)]);
        return walk.TryReplay(pose, 4.5, out var result, secondDistance: .3) ? result :
            throw new InvalidOperationException("The ordered chamfer replay failed.");
    }
}
