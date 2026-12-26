// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

namespace TedToolkit.Geometry.Tests;

internal sealed class DrawingLoopGeometryParityTests
{
    [Test]
    public async Task Should_read_outward_rectangle_runs_and_ordered_corners_for_both_windings()
    {
        // Native a_rectangles_runs_face_out_and_meet_at_its_corners.
        var rectangle = Polygon([default, new(100, 0), new(100, 60), new(0, 60)]);
        Vector2d[] away = [new(0, -1), new(1, 0), new(0, 1), new(-1, 0)];
        var (runs, corners) = DrawingLoopGeometry.GetStraightRuns(rectangle, materialInside: true);
        await Assert.That(runs.Select(run => run.Away).SequenceEqual(away)).IsTrue();
        await Assert.That(corners.Length).IsEqualTo(4);
        await Assert.That(corners[0]).IsEqualTo(new DrawingLoopCorner(new(100, 0), away[0], away[1]));
        await Assert.That(DrawingLoopGeometry.GetStraightRuns(rectangle.Reverse(), materialInside: true)
            .Runs.All(run => away.Contains(run.Away))).IsTrue();
        var hole = DrawingLoopGeometry.GetStraightRuns(rectangle, materialInside: false);
        await Assert.That(hole.Runs[0].Away).IsEqualTo(new Vector2d(0, 1));

        // The native winding integral is centered at the first vertex, so a small loop at a large
        // coordinate keeps the same normals despite cancellation in an origin-based area sum.
        const double x = 1e12;
        const double y = -1e12;
        var distant = Polygon([new(x, y), new(x + 100, y), new(x + 100, y + 60), new(x, y + 60)]);
        await Assert.That(DrawingLoopGeometry.GetStraightRuns(distant, materialInside: true)
            .Runs.Select(run => run.Away).SequenceEqual(away)).IsTrue();
    }

    [Test]
    public async Task Should_merge_collinear_neighbors_across_the_loop_start_and_skip_short_lines()
    {
        // Native lines_along_one_line_are_one_run_across_the_loops_start.
        var split = Polygon([new(40, 0), new(70, 0), new(70 + 5e-10, 0), new(100, 0),
            new(100, 60), new(0, 60), default]);
        var (runs, corners) = DrawingLoopGeometry.GetStraightRuns(split, materialInside: true);
        await Assert.That(runs.Length).IsEqualTo(4);
        await Assert.That(runs[0]).IsEqualTo(new DrawingStraightRun(default, new(100, 0), new(0, -1)));
        await Assert.That(corners.Length).IsEqualTo(4);
        await Assert.That(corners.Any(corner => corner.Point == new Point2d(40, 0))).IsFalse();
        await Assert.That(corners.Any(corner => corner.Point == new Point2d(70, 0))).IsFalse();

        var empty = DrawingLoopGeometry.GetStraightRuns(new([]), materialInside: true);
        await Assert.That(empty.Runs.IsEmpty).IsTrue();
        await Assert.That(empty.Corners.IsEmpty).IsTrue();
    }

    [Test]
    public async Task Should_treat_arcs_as_run_separators_and_identify_only_a_whole_circle()
    {
        // Native an_arc_parts_two_runs_with_no_corner and two_half_arcs_are_one_circle.
        var slot = new PlanarProfileLoop([new ProfileLine(default, new(20, 0)),
            new ProfileArc(new(20, 5), 5, -Math.PI / 2, Math.PI), new ProfileLine(new(20, 10), new(0, 10)),
            new ProfileArc(new(0, 5), 5, Math.PI / 2, Math.PI)]);
        var slotRuns = DrawingLoopGeometry.GetStraightRuns(slot, materialInside: true);
        await Assert.That(slotRuns.Runs.Length).IsEqualTo(2);
        await Assert.That(slotRuns.Corners.IsEmpty).IsTrue();
        await Assert.That(DrawingLoopGeometry.TryGetCircle(slot, out _)).IsFalse();

        var center = new Point2d(30, 40);
        var whole = new PlanarProfileLoop([new ProfileArc(center, 5, 0, Math.PI), new ProfileArc(center, 5, Math.PI, Math.PI)]);
        await Assert.That(DrawingLoopGeometry.TryGetCircle(whole, out var circle)).IsTrue();
        await Assert.That(circle).IsEqualTo((center, 5d));
        await Assert.That(DrawingLoopGeometry.TryGetCircle(whole.Reverse(), out circle)).IsTrue();
        await Assert.That(circle).IsEqualTo((center, 5d));
        var half = new PlanarProfileLoop([whole.Segments[0], new ProfileLine(new(25, 40), new(35, 40))]);
        await Assert.That(DrawingLoopGeometry.TryGetCircle(half, out _)).IsFalse();
        var opposite = new PlanarProfileLoop([whole.Segments[0], new ProfileArc(center, 5, Math.PI, -Math.PI)]);
        await Assert.That(DrawingLoopGeometry.TryGetCircle(opposite, out _)).IsFalse();
        var differentRadius = new PlanarProfileLoop([whole.Segments[0], new ProfileArc(center, 5 + 2e-9, Math.PI, Math.PI)]);
        await Assert.That(DrawingLoopGeometry.TryGetCircle(differentRadius, out _)).IsFalse();

        var marks = DrawingLoopGeometry.GetCircleMarks(center, 5);
        await Assert.That(marks.Start.DistanceTo(new(35, 40))).IsLessThan(1e-12);
        await Assert.That(marks.Middle.DistanceTo(new(25, 40))).IsLessThan(1e-12);
        await Assert.That(marks.End.DistanceTo(marks.Start)).IsLessThan(1e-12);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_include_curved_segments_in_the_winding_without_creating_straight_corners(bool quartic)
    {
        var left = new ProfileBezier(quartic ? [new(0, 2), new(-1, 1.75), new(-1, 1), new(-1, .25), default] :
            [new(0, 2), new(-1, 1.5), new(-1, .5), default]);
        var loop = new PlanarProfileLoop([new ProfileLine(default, new(2, 0)),
            new ProfileConic(new(2, 0), new(3, 1), new(2, 2), .8), new ProfileLine(new(2, 2), new(0, 2)), left]);
        var result = DrawingLoopGeometry.GetStraightRuns(loop, materialInside: true);
        await Assert.That(result.Runs.Select(run => run.Away).SequenceEqual([new(0, -1), new(0, 1)])).IsTrue();
        await Assert.That(result.Corners.IsEmpty).IsTrue();
        var reversed = DrawingLoopGeometry.GetStraightRuns(loop.Reverse(), materialInside: true);
        await Assert.That(reversed.Runs.Select(run => run.Away).SequenceEqual([new(0, 1), new(0, -1)])).IsTrue();
    }

    [Test]
    public async Task Should_project_onto_infinite_lines_and_face_parallel_lines_at_their_overlap()
    {
        // Native a_foot_is_square_under_its_point and parallel_lines_face_each_other_where_they_overlap.
        var axis = (new Point2d(0, 0), new Point2d(10, 0));
        await Assert.That(DrawingLoopGeometry.TryGetLineFoot(new(3, 4), axis, out var foot)).IsTrue();
        await Assert.That(foot).IsEqualTo(new Point2d(3, 0));
        await Assert.That(DrawingLoopGeometry.TryGetLineFoot(new(30, 4), axis, out foot)).IsTrue();
        await Assert.That(foot).IsEqualTo(new Point2d(30, 0));
        await Assert.That(DrawingLoopGeometry.TryGetLineFoot(new(3, 4), (default, default), out _)).IsFalse();
        await Assert.That(DrawingLoopGeometry.AreParallel(axis, (new(5, 2), new(-1, 2)))).IsTrue();
        await Assert.That(DrawingLoopGeometry.AreParallel(axis, (default, new(10, 1)))).IsFalse();
        await Assert.That(DrawingLoopGeometry.AreParallel(axis, (default, new(1e-9, 0)))).IsFalse();
        await Assert.That(DrawingLoopGeometry.InSameDirection(new(1, 0), new(1, 0))).IsTrue();
        await Assert.That(DrawingLoopGeometry.InSameDirection(new(1, 0), new(-1, 0))).IsFalse();

        var a = (new Point2d(0, 0), new Point2d(60, 0));
        await CheckFacing((new(90, 20), new(30, 20)), (new(45, 0), new(45, 20)));
        await CheckFacing((new(80, 20), new(90, 20)), (new(60, 0), new(60, 20)));
        await CheckFacing((new(-30, -5), new(-10, -5)), (new(0, 0), new(0, -5)));
        await Assert.That(DrawingLoopGeometry.TryGetFacing(a, (new(0, 5), new(10, 6)), out _)).IsFalse();

        async Task CheckFacing((Point2d Start, Point2d End) b, (Point2d First, Point2d Second) expected)
        {
            await Assert.That(DrawingLoopGeometry.TryGetFacing(a, b, out var facing)).IsTrue();
            await Assert.That(facing).IsEqualTo(expected);
        }
    }

    private static PlanarProfileLoop Polygon(Point2d[] points) => new([.. Enumerable.Range(0, points.Length)
        .Select(i => new ProfileLine(points[i], points[(i + 1) % points.Length]))]);
}
