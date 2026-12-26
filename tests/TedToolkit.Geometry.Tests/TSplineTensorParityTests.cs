// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays solidcore-nurbs/src/tspline/tests.rs::regular_tspline_is_the_tensor_nurbs_surface,
// t_mesh and as_one_tensor_is_regular_and_the_same_surface. Uses the pinned LCG and square picks.

namespace TedToolkit.Geometry.Tests;

internal sealed class TSplineTensorParityTests
{
    [Test]
    [Arguments(2)]
    [Arguments(3)]
    [Arguments(4)]
    public async Task Should_round_trip_the_weighted_tensor_with_the_original_knots_and_control_order(int seed)
    {
        var source = seed switch
        {
            2 => Net(2, 3, 3, [0, 0, 0, 0, .2, .45, .5, .8, 1, 1, 1, 1], [0, 0, 0, 0, .3, .6, 1, 1, 1, 1]),
            3 => Net(3, 3, 1, [0, 0, 0, 0, .5, .5, 1, 1, 1, 1], [0, 0, .4, 1, 1]),
            _ => Net(4, 5, 3, [0, 0, 0, 0, 0, 0, .3, .7, 1, 1, 1, 1, 1, 1], [0, 0, 0, 0, .5, 1, 1, 1, 1]),
        };
        var cage = TSplineSurface3d.FromTensor(source);
        await Assert.That(cage.IsRegular).IsTrue();
        await Assert.That(ReferenceEquals(cage.AsOneTensor(), cage)).IsTrue();
        await Assert.That(cage.ActiveSurfaceBounds).IsEqualTo(source.ActiveSurfaceBounds);
        await Assert.That(cage.ControlPoints.Length).IsEqualTo(source.ControlPoints.Length);
        var replay = cage.ToTensor();
        await Assert.That(replay.KnotsU.SequenceEqual(source.KnotsU)).IsTrue();
        await Assert.That(replay.KnotsV.SequenceEqual(source.KnotsV)).IsTrue();
        await Assert.That(replay.Weights.SequenceEqual(source.Weights)).IsTrue();
        for (var i = 0; i < source.ControlPointCountU; i++)
            for (var j = 0; j < source.ControlPointCountV; j++)
            {
                var from = i * source.ControlPointCountV + j;
                var to = j * source.ControlPointCountU + i;
                await Assert.That(cage.Weights[to]).IsEqualTo(source.Weights[from]);
                await Assert.That(cage.ControlPoints[to].OffsetFrom(source.ControlPoints[from]).Length).IsLessThan(1e-13);
                await Assert.That(replay.ControlPoints[from]).IsEqualTo(cage.ControlPoints[to]);
            }
        await CheckGrid(source, cage, source.ActiveSurfaceBounds, 40, 1e-12);
        await CheckGrid(source, replay, source.ActiveSurfaceBounds, 40, 1e-12);
    }

    [Test]
    public async Task Should_clamp_open_input_but_retain_an_authored_frame_rectangle()
    {
        var open = Net(5, 3, 3, Sequence(10), Sequence(9));
        var cage = TSplineSurface3d.FromTensor(open);
        var replay = cage.ToTensor();
        await Assert.That(cage.ActiveSurfaceBounds).IsEqualTo(open.ActiveSurfaceBounds);
        await Assert.That(replay.KnotsU.SequenceEqual(new double[] { 3, 3, 3, 3, 4, 5, 6, 6, 6, 6 })).IsTrue();
        await Assert.That(replay.KnotsV.SequenceEqual(new double[] { 3, 3, 3, 3, 4, 5, 5, 5, 5 })).IsTrue();
        await CheckGrid(open, cage, open.ActiveSurfaceBounds, 30, 1e-12);
        await CheckGrid(open, replay, open.ActiveSurfaceBounds, 30, 1e-12);

        // A cubic with three equal outermost values can reproduce its own
        // frame, even though the chart does not start on that exterior line.
        var framed = TSplineSurface3d.CreateFlat(100, 60, 4, 3);
        var authored = framed.ToTensor();
        await Assert.That(authored.KnotsU[0]).IsEqualTo(-1d);
        await Assert.That(authored.DomainU.Start).IsEqualTo(0d);
        await Assert.That(authored.DomainU.End).IsEqualTo(4d);
        await Assert.That(authored.Weights.IsEmpty).IsTrue();
        var imported = TSplineSurface3d.FromTensor(authored);
        await Assert.That(imported.KnotsU.SequenceEqual(framed.KnotsU)).IsTrue();
        await Assert.That(imported.KnotsV.SequenceEqual(framed.KnotsV)).IsTrue();
        await Assert.That(imported.ControlPoints.SequenceEqual(framed.ControlPoints)).IsTrue();
        await CheckGrid(authored, framed, framed.ActiveSurfaceBounds, 12, 1e-10);

        var even = Net(6, 2, 3, Sequence(9), Sequence(9));
        await Assert.That(() => TSplineSurface3d.FromTensor(even)).Throws<NotSupportedException>();
    }

    [Test]
    public async Task Should_complete_the_split_cubic_cage_after_raising_control_thirty()
    {
        var split = TSplineSurface3d.CreateFlat(100, 60, 4, 4).SplitCells([new(1.5, 1.5)]);
        var lifted = split.MoveControlPoints([new(30, new(0, 0, 7))]);
        await Assert.That(lifted.IsRegular).IsFalse();
        await Assert.That(() => lifted.ToTensor()).Throws<NotSupportedException>();
        var one = lifted.AsOneTensor();
        await Assert.That(one.IsRegular).IsTrue();
        await Assert.That(one.ControlPoints.Length).IsEqualTo(64);
        await Assert.That(one.KnotsU.SequenceEqual(lifted.KnotsU)).IsTrue();
        await Assert.That(one.KnotsV.SequenceEqual(lifted.KnotsV)).IsTrue();
        await Assert.That(lifted.IsRegular).IsFalse();
        await Assert.That(split.ControlPoints[30].Z).IsEqualTo(0d);
        await Assert.That(lifted.ControlPoints[30].Z).IsEqualTo(7d);
        await CheckGrid(lifted, one, lifted.ActiveSurfaceBounds, 60, 1e-10);
        var tensor = one.ToTensor();
        await CheckGrid(lifted, tensor.Extract(tensor.ActiveSurfaceBounds), lifted.ActiveSurfaceBounds, 60, 1e-10);
    }

    [Test]
    public async Task Should_accumulate_in_homogeneous_coordinates_at_the_missing_crossing()
    {
        // (2,1) is absent. The old edge controls with weights 2 and 6
        // contribute half each: (8,6,10,4), projecting to (2,1.5,2.5).
        var partial = new TSplineSurface3d(1, 1, [0, 1, 2], [0, 1, 2], RowsAndColumns(3, 3, 1, 1),
            [default, new(1, 0, 0), new(2, 0, -2), new(0, 1, 0), new(1, 1, 0),
             new(0, 2, 0), new(1, 2, 0), new(2, 2, 4)], [1, 1, 2, 1, 1, 1, 1, 6]);
        var grid = partial.AsOneTensor();
        await Assert.That(grid.IsRegular).IsTrue();
        await Assert.That(grid.Weights[5]).IsEqualTo(4d);
        await Assert.That(grid.ControlPoints[5]).IsEqualTo(new Point3d(2, 1.5, 2.5));
        var patch = grid.ToTensor();
        await Assert.That(patch.Weights[7]).IsEqualTo(4d);
        await Assert.That(patch.ControlPoints[7]).IsEqualTo(grid.ControlPoints[5]);
        await CheckGrid(partial, patch, partial.ActiveSurfaceBounds, 17, 1e-12);
    }

    [Test]
    public async Task Should_extend_the_native_short_row_on_a_weighted_open_bicubic_mesh()
    {
        var random = new TestSequence(1);
        var points = new Point3d[46];
        for (var i = 0; i < points.Length; i++)
            points[i] = random.NextPoint();
        var weights = new double[points.Length];
        for (var i = 0; i < weights.Length; i++)
            weights[i] = .5 + random.Unit();
        var original = new TSplineSurface3d(3, 3, Sequence(7), Sequence(7), RowsAndColumns(7, 7, 3, 3), points, weights);
        var tensor = original.AsOneTensor();
        await Assert.That(tensor.IsRegular).IsTrue();
        await Assert.That(tensor.ControlPoints.Length).IsEqualTo(49);
        await CheckGrid(original, tensor, original.ActiveSurfaceBounds, 60, 1e-10);
        await CheckGrid(original, tensor.ToTensor(), original.ActiveSurfaceBounds, 60, 1e-10);
    }

    [Test]
    public async Task Should_retain_the_authored_junctions_when_a_cut_is_ambiguous_or_above_the_work_limit()
    {
        var repeated = new TSplineSurface3d(1, 1, [0, 1, 1, 2], [0, 1, 2], RowsAndColumns(4, 3, 1, 1),
            new Point3d[10], Enumerable.Repeat(1d, 10).ToArray());
        await Assert.That(repeated.IsRegular).IsFalse();
        await Assert.That(ReferenceEquals(repeated, repeated.AsOneTensor())).IsTrue();
        await Assert.That(() => repeated.ToTensor()).Throws<NotSupportedException>();

        // All distinct interior stations count, including already complete
        // lines: 4094 columns and 5 rows exceed the pin's 4096-cut limit.
        var count = 4096 * 6 + 2;
        var wide = new TSplineSurface3d(1, 1, Sequence(4096), Sequence(7), RowsAndColumns(4096, 7, 3, 1),
            new Point3d[count], Enumerable.Repeat(1d, count).ToArray());
        await Assert.That(ReferenceEquals(wide, wide.AsOneTensor())).IsTrue();
    }

    private static TSplineRun[] RowsAndColumns(int nu, int nv, int shortRow, int end)
    {
        var runs = new TSplineRun[nu + nv];
        for (var i = 0; i < nu; i++)
            runs[i] = new(true, i, 0, nv - 1);
        for (var j = 0; j < nv; j++)
            runs[nu + j] = new(false, j, 0, j == shortRow ? end : nu - 1);
        return runs;
    }

    private static double[] Sequence(int n) => Enumerable.Range(0, n).Select(k => (double)k).ToArray();

    private static BSplineSurface Net(int seed, int degreeU, int degreeV, double[] u, double[] v)
    {
        var random = new TestSequence((ulong)seed);
        var nu = u.Length - degreeU - 1;
        var nv = v.Length - degreeV - 1;
        var points = new Point3d[nu * nv];
        var weights = new double[points.Length];
        for (var j = 0; j < nv; j++)
            for (var i = 0; i < nu; i++)
            {
                var at = i * nv + j;
                points[at] = random.NextPoint();
                weights[at] = .5 + random.Unit();
            }
        return BSplineSurface.CreateUnclamped(degreeU, degreeV, points, u, v, weights);
    }

    private static async Task CheckGrid(ISurface3d source, ISurface3d result, Bounds2d chart, int count, double limit)
    {
        var worst = 0d;
        for (var i = 0; i <= count; i++)
            for (var j = 0; j <= count; j++)
            {
                var u = chart.Min.X + (chart.Max.X - chart.Min.X) * i / count;
                var v = chart.Min.Y + (chart.Max.Y - chart.Min.Y) * j / count;
                var offset = source.Evaluate(u, v).OffsetFrom(result.Evaluate(u, v));
                worst = Math.Max(worst, offset.Length);
            }
        await Assert.That(worst).IsLessThan(limit);
    }

    // tspline/tests.rs::Lcg reads points in row order, with U varying fastest.
    private sealed class TestSequence(ulong state)
    {
        public double Unit()
        {
            state = unchecked(state * 6364136223846793005UL + 1442695040888963407UL);
            return (state >> 11) / 9007199254740992d;
        }

        public Point3d NextPoint() => new(Unit() * 10, Unit() * 10, Unit() * 10);
    }
}
