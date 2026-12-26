// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Public replays of solidcore-nurbs/src/tspline/tests.rs, including the
// authored frame, edge shares, square splits and rectangular merges.

namespace TedToolkit.Geometry.Tests;

internal sealed class TSplineCellParityTests
{
    [Test]
    public async Task Should_display_the_visible_cage_and_evaluate_the_rectangle_through_its_corners()
    {
        var cage = TSplineSurface3d.CreateFlat(100, 60, 4, 3);
        await Assert.That(cage.ControlPoints.Length).IsEqualTo(42);
        await Assert.That(cage.GetFrameVertices().Count(hidden => !hidden)).IsEqualTo(20);
        await Assert.That(cage.GetCageLines().Length).IsEqualTo(31);
        var cells = cage.GetCells();
        await Assert.That(cells.Length).IsEqualTo(12);
        var cell = cells.Single(c => c.At == new Point2d(1.5, 2.5));
        await Assert.That(cell.Outline.Length).IsEqualTo(4);
        await Assert.That(cell.Point.OffsetFrom(new(37.5, 50, 0)).Length).IsLessThan(1e-12);
        var worst = 0d;
        for (var i = 0; i <= 12; i++)
            for (var j = 0; j <= 12; j++)
            {
                var u = i / 3d;
                var v = j / 4d;
                var point = cage.Evaluate(u, v);
                worst = Math.Max(worst, point.OffsetFrom(new(25 * u, 20 * v, 0)).Length);
            }
        await Assert.That(worst).IsLessThan(1e-12);
        var (_, du, dv) = cage.EvaluateWithDerivatives(4, 3);
        await Assert.That(du.Subtract(new(25, 0, 0)).Length).IsLessThan(1e-12);
        await Assert.That(dv.Subtract(new(0, 20, 0)).Length).IsLessThan(1e-12);
    }

    [Test]
    public async Task Should_trace_local_rays_through_short_rows_and_repeat_only_the_outer_index()
    {
        var runs = new TSplineRun[14];
        for (var i = 0; i < 7; i++)
        {
            runs[i] = new(true, i, 0, 6);
            runs[i + 7] = new(false, i, 0, i == 3 ? 3 : 6);
        }
        var knots = Enumerable.Range(0, 7).Select(i => (double)i).ToArray();
        var cage = new TSplineSurface3d(3, 3, knots, knots, runs, new Point3d[46], Enumerable.Repeat(1d, 46).ToArray());
        await Assert.That(cage.GetVertexIndices(29)).IsEqualTo((4, 4));
        await Assert.That(cage.GetLocalKnots(23).U.SequenceEqual(new double[] { 0, 1, 2, 3, 4 })).IsTrue();
        await Assert.That(cage.GetLocalKnots(29).V.SequenceEqual(new double[] { 1, 2, 4, 5, 6 })).IsTrue();
        await Assert.That(cage.GetLocalKnots(18).V.SequenceEqual(new double[] { 0, 1, 2, 4, 5 })).IsTrue();
        await Assert.That(cage.GetLocalKnots(0).U.SequenceEqual(new double[] { 0, 0, 0, 1, 2 })).IsTrue();
        await Assert.That(cage.GetLocalKnots(38).V.SequenceEqual(new double[] { 2, 4, 5, 6, 6 })).IsTrue();
    }

    [Test]
    public async Task Should_propagate_each_visible_displacement_to_the_cubic_frame()
    {
        var cage = TSplineSurface3d.CreateFlat(100, 60, 4, 4);
        foreach (var (vertex, u, expected) in new[] { (8, 0, 10d), (10, 2, 20d / 3), (17, 2, 0d) })
        {
            var moved = cage.MoveControlPoints([new(vertex, new(0, 0, 10))]);
            await Assert.That(moved.Evaluate(u, 0).Z).IsEqualTo(expected).Within(1e-12);
        }
        var twice = cage.MoveControlPoints([new(8, new(0, 0, 4)), new(8, new(0, 0, 6))]);
        await Assert.That(twice.Evaluate(0, 0).Z).IsEqualTo(10d).Within(1e-12);
        await Assert.That(cage.ControlPoints[8].Z).IsEqualTo(0d);
        await Assert.That(() => cage.MoveControlPoints([new(0, new(0, 0, 1))])).Throws<ArgumentException>();
        await Assert.That(() => cage.MoveControlPoints([new(8, new(double.NaN, 0, 0))])).Throws<ArgumentException>();
    }

    [Test]
    public async Task Should_split_only_one_cell_and_recover_the_authored_surface_from_its_quarters()
    {
        var original = TSplineSurface3d.CreateFlat(100, 60, 4, 4);
        var split = original.SplitCells([new(1.5, 1.5)]);
        await Assert.That(split.ControlPoints.Length).IsEqualTo(54);
        await Assert.That(split.IsRegular).IsFalse();
        var cells = split.GetCells();
        await Assert.That(cells.Length).IsEqualTo(19);
        await Assert.That(cells.Single(c => c.At == new Point2d(1.5, 2.5)).Outline.Length).IsEqualTo(5);
        var controls = split.ControlPoints.ToArray();
        await Assert.That(original.ControlPoints.ToArray().All(p => controls.Contains(p))).IsTrue();
        await Assert.That(controls.Contains(new(37.5, 15, 0))).IsTrue();
        await Assert.That(controls.Contains(new(37.5, 22.5, 0))).IsTrue();
        await Assert.That(controls.Contains(new(25, 22.5, 0))).IsTrue();
        var merged = split.MergeCells(Quarters(1.5, 1.5));
        await SameCage(original, merged);
    }

    [Test]
    [Arguments(.5, .5, 2)]
    [Arguments(1.5, .5, 1)]
    [Arguments(3.5, 2.5, 1)]
    public async Task Should_extend_a_boundary_cut_across_the_frame_and_hold_all_four_sides(double u, double v, int extra)
    {
        var original = TSplineSurface3d.CreateFlat(100, 60, 4, 4);
        var split = original.SplitCells([new(u, v)]);
        await Assert.That(split.ControlPoints.Length).IsEqualTo(54 + extra);
        var middle = Array.IndexOf(split.ControlPoints.ToArray(), new Point3d(25 * u, 15 * v, 0));
        var moved = split.MoveControlPoints([new(middle, new(0, 0, 10))]);
        await Assert.That(moved.Evaluate(u, v).Z).IsGreaterThan(1d);
        var deviation = 0d;
        for (var k = 0; k <= 40; k++)
        {
            var t = k / 10d;
            deviation = Math.Max(deviation, Math.Abs(moved.Evaluate(t, 0).Z));
            deviation = Math.Max(deviation, Math.Abs(moved.Evaluate(t, 4).Z));
            deviation = Math.Max(deviation, Math.Abs(moved.Evaluate(0, t).Z));
            deviation = Math.Max(deviation, Math.Abs(moved.Evaluate(4, t).Z));
        }
        await Assert.That(deviation).IsLessThan(1e-12);
        await SameCage(original, split.MergeCells(Quarters(u, v)));
    }

    [Test]
    public async Task Should_merge_whole_rectangles_and_refuse_missing_or_duplicate_cells()
    {
        var cage = TSplineSurface3d.CreateFlat(100, 60, 4, 4);
        var merged = cage.MergeCells([new(.5, .5), new(1.5, .5), new(.5, 1.5), new(1.5, 1.5)]);
        await Assert.That(merged.ControlPoints.Length).IsEqualTo(48);
        await Assert.That(merged.GetCells().Length).IsEqualTo(13);
        await Assert.That(() => cage.MergeCells([new(.5, .5), new(1.5, 1.5)])).Throws<ArgumentException>();
        await Assert.That(() => cage.MergeCells([new(.5, .5), new(1.5, .5), new(.5, 1.5)])).Throws<ArgumentException>();
        await Assert.That(() => cage.MergeCells([new(.5, .5), new(.5, .5)])).Throws<ArgumentException>();
        await Assert.That(() => cage.SplitCells([new(1, 1.5)])).Throws<ArgumentException>();
        await Assert.That(() => cage.SplitCells([new(9, 1.5)])).Throws<ArgumentException>();
        await Assert.That(() => cage.SplitCells([new(.5, .5), new(.5, .5)])).Throws<ArgumentException>();
        await Assert.That(cage.GetCells().Length).IsEqualTo(16);
    }

    [Test]
    public async Task Should_blend_points_and_weights_separately_when_authoring_a_rational_cell()
    {
        TSplineRun[] runs = [new(true, 0, 0, 1), new(true, 1, 0, 1), new(false, 0, 0, 1), new(false, 1, 0, 1)];
        Point3d[] points = [default, new(4, 0, 0), new(0, 2, 0), new(4, 2, 8)];
        var cage = new TSplineSurface3d(1, 1, [0, 1], [0, 1], runs, points, [1, 3, 5, 7]);
        await Assert.That(cage.Evaluate(.5, .5)).IsEqualTo(new Point3d(2.5, 1.5, 3.5));
        var split = cage.SplitCells([new(.5, .5)]);
        await Assert.That(split.ControlPoints[4]).IsEqualTo(new Point3d(2, 1, 2));
        await Assert.That(split.Weights[4]).IsEqualTo(4d);
        await SameCage(cage, split.MergeCells(Quarters(.5, .5)));
    }

    [Test]
    public async Task Should_reject_malformed_meshes_invalid_controls_and_excessive_creation_requests()
    {
        var flat = TSplineSurface3d.CreateFlat(1, 1, 1, 1, 1);
        var points = flat.ControlPoints.ToArray();
        var runs = flat.Runs.ToArray();
        var weights = flat.Weights.ToArray();
        await Assert.That(() => TSplineSurface3d.CreateFlat(1, 1, 65, 1)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => TSplineSurface3d.CreateFlat(double.NaN, 1, 1, 1)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => new TSplineSurface3d(1, 1, new double[4097], [0, 1], [], [], [])).Throws<NotSupportedException>();
        await Assert.That(() => new TSplineSurface3d(2, 1, [0, 1], [0, 1], runs, points, weights)).Throws<NotSupportedException>();
        await Assert.That(() => new TSplineSurface3d(1, 1, [0, 1], [0, 1], runs[1..], points, weights)).Throws<ArgumentException>();
        await Assert.That(() => new TSplineSurface3d(1, 1, [0, 1], [0, 1], runs, points[1..], weights)).Throws<ArgumentException>();
        await Assert.That(() => new TSplineSurface3d(1, 1, [0, 1], [0, 1], runs, points, [1, 0, 1, 1])).Throws<ArgumentException>();
        var grid = TSplineSurface3d.CreateFlat(10, 5, 2, 2, 1);
        var bad = grid.Runs.ToArray();
        bad[1] = new(true, 1, 0, 1);
        bad[4] = new(false, 1, 0, 1);
        await Assert.That(() => new TSplineSurface3d(1, 1, [0, 1, 2], [0, 1, 2], bad,
            new Point3d[9], Enumerable.Repeat(1d, 9).ToArray())).Throws<ArgumentException>();
    }

    private static Point2d[] Quarters(double u, double v) =>
        [new(u - .25, v - .25), new(u + .25, v - .25), new(u - .25, v + .25), new(u + .25, v + .25)];

    private static async Task SameCage(TSplineSurface3d expected, TSplineSurface3d actual)
    {
        await Assert.That(actual.Runs.SequenceEqual(expected.Runs)).IsTrue();
        await Assert.That(actual.KnotsU.SequenceEqual(expected.KnotsU)).IsTrue();
        await Assert.That(actual.KnotsV.SequenceEqual(expected.KnotsV)).IsTrue();
        await Assert.That(actual.ControlPoints.SequenceEqual(expected.ControlPoints)).IsTrue();
        await Assert.That(actual.Weights.SequenceEqual(expected.Weights)).IsTrue();
    }
}
