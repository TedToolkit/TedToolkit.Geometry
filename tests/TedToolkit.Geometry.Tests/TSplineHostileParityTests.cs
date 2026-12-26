// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays solidcore-nurbs/src/tspline/tests.rs::{tmesh_validation_refuses_malformed_meshes,
// a_tensor_with_a_bad_control_is_refused, hostile_tspline_input_is_refused}.

namespace TedToolkit.Geometry.Tests;

internal sealed class TSplineHostileParityTests
{
    [Test]
    public async Task Should_accept_overlapping_edges_and_opposed_junctions_but_refuse_free_ends_and_L_corners()
    {
        var line = Uniform(5);
        var grid = Tensor(5);
        await Assert.That(Linear(grid, 25).IsRegular).IsTrue();

        // Omitting the middle of row 2 deletes exactly the crossing at (2,2).
        // The repeated column is a second description of existing edges.
        TSplineRun[] junctions =
        [
            .. grid.Where(r => r != Row(2, 0, 4)), Column(2, 0, 4), Row(2, 0, 1), Row(2, 3, 4)
        ];
        var pair = Linear(junctions, 24);
        await Assert.That(pair.IsRegular).IsFalse();
        await Assert.That(pair.ControlPoints.Length).IsEqualTo(24);
        await Assert.That(pair.Runs.Length).IsEqualTo(11);
        await Assert.That(pair.Runs.Contains(Column(2, 0, 4))).IsTrue();

        // Supply the actual number of crossings even on malformed grids. A count
        // mismatch downstream must not make a broken junction look rejected.
        TSplineRun[] frame = [Column(0, 0, 4), Column(4, 0, 4), Row(0, 0, 4), Row(4, 0, 4)];
        TSplineRun[] dangling =
        [
            .. frame, Column(1, 0, 4), Column(3, 0, 4), Row(1, 0, 4),
            Row(2, 0, 4), Row(3, 0, 1), Column(2, 0, 3)
        ];
        TSplineRun[] elbow =
        [
            .. frame, Column(1, 0, 4), Column(3, 0, 4), Row(1, 0, 4),
            Row(3, 0, 4), Row(2, 0, 2), Column(2, 0, 2), Column(2, 3, 4)
        ];
        await Assert.That(() => Linear(dangling, 21)).Throws<ArgumentException>();
        await Assert.That(() => Linear(elbow, 23)).Throws<ArgumentException>();
        var interior = grid.Where(r => r.Line > 0 && r.Line < 4).ToArray();
        var missing = grid.Where(r => r != Column(2, 0, 4)).ToArray();
        await Assert.That(() => Linear(interior, 9)).Throws<ArgumentException>();
        await Assert.That(() => Linear(missing, 20)).Throws<ArgumentException>();

        TSplineSurface3d Linear(TSplineRun[] runs, int count) =>
            new(1, 1, line, line, runs, new Point3d[count], Units(count));
    }

    [Test]
    public async Task Should_refuse_invalid_indices_and_parameter_lines_before_materializing_a_mesh()
    {
        var grid = Tensor(5);
        await Assert.That(() => Read([0, 1, double.NaN, 3, 4], grid)).Throws<ArgumentException>();
        await Assert.That(() => Read([0, 2, 1, 3, 4], grid)).Throws<ArgumentException>();
        var line = Uniform(5);
        await Assert.That(() => Read(line, [Column(9, 0, 4)])).Throws<ArgumentException>();
        await Assert.That(() => Read(line, [Column(1, 3, 3)])).Throws<ArgumentException>();

        // The size checks run before mesh allocation, topology and control counts.
        // Pass only the two axes: the rejected 2048² product never owns a control net.
        await Assert.That(() => Grid(4097, 2)).Throws<NotSupportedException>();
        await Assert.That(() => Grid(2048, 2048)).Throws<NotSupportedException>();
        await Assert.That(() => Grid(1, 3)).Throws<ArgumentException>();

        static TSplineSurface3d Read(double[] u, TSplineRun[] runs) =>
            new(1, 1, u, Uniform(5), runs, new Point3d[25], Units(25));

        static TSplineSurface3d Grid(int u, int v) => new(1, 1, Uniform(u), Uniform(v), [], [], []);
    }

    [Test]
    public async Task Should_refuse_bad_tensor_controls_before_counting_clamping_or_reading_a_tensor_mesh()
    {
        // The tensor is immutable. Both clamped and raw-net readers validate
        // controls eagerly, before a malformed surface could reach FromTensor.
        Point3d[] points = new Point3d[4];
        var weights = Units(4);
        double[] knots = [0, 0, 1, 1];
        var good = TSplineSurface3d.FromTensor(BSplineSurface.FromControlNet(1, 1, points, knots, knots, weights));
        await Assert.That(good.ControlPoints.Length).IsEqualTo(4);
        await Assert.That(good.Evaluate(.4, .6)).IsEqualTo(default(Point3d));

        points[1] = new(double.NaN, 0, 0);
        await Assert.That(() => Clamped()).Throws<ArgumentException>();
        await Assert.That(() => Net()).Throws<ArgumentException>();
        points[1] = default;
        weights[1] = 0;
        await Assert.That(() => Clamped()).Throws<ArgumentException>();
        await Assert.That(() => Net()).Throws<ArgumentException>();
        await Assert.That(good.Weights[1]).IsEqualTo(1d);

        BSplineSurface Clamped() => new(1, 1, points, knots, knots, weights);
        BSplineSurface Net() => BSplineSurface.FromControlNet(1, 1, points, knots, knots, weights);
    }

    [Test]
    public async Task Should_refuse_nonfinite_positions_unusable_weights_short_nets_and_unsupported_degrees()
    {
        var lines = Uniform(7);
        var runs = Tensor(7);
        runs[10] = Row(3, 0, 3);
        var (points, weights) = Controls(1, 46);
        var valid = Make(3, points, weights);
        await Assert.That(valid.ControlPoints.Length).IsEqualTo(46);
        await Assert.That(valid.Weights.SequenceEqual(weights)).IsTrue();

        var bad = points.ToArray();
        bad[3] = new(double.NaN, 0, 0);
        await Assert.That(() => Make(3, bad, weights)).Throws<ArgumentException>();
        var wrong = weights.ToArray();
        wrong[0] = 0;
        await Assert.That(() => Make(3, points, wrong)).Throws<ArgumentException>();
        wrong[0] = double.PositiveInfinity;
        await Assert.That(() => Make(3, points, wrong)).Throws<ArgumentException>();
        await Assert.That(() => Make(3, points[1..], weights[1..])).Throws<ArgumentException>();
        await Assert.That(() => Make(2, points, weights)).Throws<NotSupportedException>();
        await Assert.That(() => Make(0, points, weights)).Throws<NotSupportedException>();
        // Odd nine is a valid degree in principle. It needs ten lines in U.
        await Assert.That(() => Make(9, points, weights)).Throws<ArgumentException>();

        TSplineSurface3d Make(int degree, Point3d[] at, double[] by) => new(degree, 3, lines, lines, runs, at, by);
    }

    [Test]
    public async Task Should_check_the_actual_frame_then_each_vertex_support_and_the_active_domain()
    {
        var lines = Uniform(7);
        var runs = Tensor(7);
        runs[9] = Row(2, 0, 3);
        var (points, weights) = Controls(3, 46);
        var cubic = new TSplineSurface3d(3, 3, lines, lines, runs, points, weights);
        await Assert.That(cubic.ControlPoints.Length).IsEqualTo(46);
        await Assert.That(() => new TSplineSurface3d(5, 5, lines, lines, runs, points, weights)).Throws<ArgumentException>();

        // These lines are finite and nondecreasing. The first net loses a
        // single support while the second has no positive-width U interval.
        var (p, w) = Controls(2, 25);
        await Assert.That(() => new TSplineSurface3d(3, 3, [0, 0, 0, 1, 2], Uniform(5), Tensor(5), p, w))
            .Throws<ArgumentException>();
        await Assert.That(() => new TSplineSurface3d(3, 3, [0, 1, 1, 2], Uniform(4), Tensor(4), p[..16], w[..16]))
            .Throws<ArgumentException>();
    }

    [Test]
    public async Task Should_refuse_every_hostile_query_and_leave_no_partial_run_after_a_bad_cut()
    {
        var grid = Uniform(7);
        var runs = Tensor(7);
        runs[10] = Row(3, 0, 3);
        var (points, weights) = Controls(1, 46);
        var cage = new TSplineSurface3d(3, 3, grid, grid, runs, points, weights);
        var snapshot = cage.ControlPoints.ToArray();
        foreach (var (u, v) in new[] { (double.NaN, 2d), (2, double.PositiveInfinity), (.5, 2), (2, 5.5) })
        {
            await Assert.That(() => cage.Evaluate(u, v)).Throws<ArgumentOutOfRangeException>();
            await Assert.That(() => cage.EvaluateWithDerivatives(u, v)).Throws<ArgumentOutOfRangeException>();
            await Assert.That(() => cage.EvaluateBlendingFunction(0, u, v)).Throws<ArgumentOutOfRangeException>();
        }
        var absent = cage.ControlPoints.Length + 5;
        await Assert.That(() => cage.EvaluateBlendingFunction(absent, 2, 2)).Throws<ArgumentOutOfRangeException>();

        TSplineCut[] invalid =
        [
            new(true, double.NaN, 1, 2), new(true, 2.5, 2, 1), new(true, 2.5, 2, double.PositiveInfinity),
            new(true, .5, 1, 2), new(false, 5, 1, 2), new(false, 9, 1, 2), new(true, 2.5, 8, 9)
        ];
        foreach (var cut in invalid)
            await Assert.That(() => cage.Refine([cut])).Throws<ArgumentException>();

        var useful = new TSplineCut(true, 2.5, 1, 2);
        await Assert.That(() => cage.Refine(Enumerable.Repeat(useful, 5000).ToArray())).Throws<NotSupportedException>();
        await Assert.That(cage.ControlPoints.Length).IsEqualTo(46);
        await Assert.That(cage.KnotsU.SequenceEqual(grid)).IsTrue();
        await Assert.That(cage.ControlPoints.SequenceEqual(snapshot)).IsTrue();
        TSplineCut[] full = [new(true, 2.5, 1, 5)];
        var once = cage.Refine(full);
        var twice = once.Refine(full);
        await Assert.That(once.KnotsU.SequenceEqual(twice.KnotsU)).IsTrue();
        await Assert.That(once.KnotsV.SequenceEqual(twice.KnotsV)).IsTrue();
        await Assert.That(once.Runs.SequenceEqual(twice.Runs)).IsTrue();
        await Assert.That(once.ControlPoints.SequenceEqual(twice.ControlPoints)).IsTrue();
        await Assert.That(once.Weights.SequenceEqual(twice.Weights)).IsTrue();
    }

    private static TSplineRun Column(int line, int first, int last) => new(true, line, first, last);
    private static TSplineRun Row(int line, int first, int last) => new(false, line, first, last);

    private static TSplineRun[] Tensor(int n)
    {
        var result = new TSplineRun[n * 2];
        for (var i = 0; i < n; i++)
        {
            result[i] = Column(i, 0, n - 1);
            result[n + i] = Row(i, 0, n - 1);
        }
        return result;
    }

    private static double[] Uniform(int n) => Enumerable.Range(0, n).Select(i => (double)i).ToArray();
    private static double[] Units(int n) => Enumerable.Repeat(1d, n).ToArray();

    private static (Point3d[] Points, double[] Weights) Controls(ulong seed, int n)
    {
        var points = new Point3d[n];
        var weights = new double[n];
        for (var i = 0; i < n; i++)
            points[i] = new(10 * Unit(), 10 * Unit(), 10 * Unit());
        for (var i = 0; i < n; i++)
            weights[i] = .5 + Unit();
        return (points, weights);

        double Unit()
        {
            seed = unchecked(seed * 6364136223846793005UL + 1442695040888963407UL);
            return (seed >> 11) / 9007199254740992d;
        }
    }
}
