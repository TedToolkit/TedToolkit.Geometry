// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-nurbs/src/tspline/{mod,cage}.rs and tests.rs:824,892.

namespace TedToolkit.Geometry.Tests;

internal sealed class TSplineKernelGridParityTests
{
    [Test]
    public async Task Should_make_a_quintic_grid_outside_the_saved_surface_creation_limits()
    {
        var grid = TSplineSurface3d.CreateFlatGrid(200_000, 75, 65, 3, 5);
        await Assert.That(grid.ControlPoints.Length).IsEqualTo(70 * 8);
        await Assert.That(grid.GetFrameVertices().Count(hidden => !hidden)).IsEqualTo(66 * 4);
        await Assert.That(grid.KnotsU[0]).IsEqualTo(-2d);
        await Assert.That(grid.KnotsU[^1]).IsEqualTo(67d);
        // The first exterior Greville average is (-2 - 2 - 2 - 1 + 0) / 5.
        await Assert.That(grid.ControlPoints[0].X).IsEqualTo(200_000 * (-7d / 5) / 65);
        await Assert.That(grid.Evaluate(32.5, 1.5).OffsetFrom(new(100_000, 37.5, 0)).Length).IsLessThan(1e-9);
        await Assert.That(() => TSplineSurface3d.CreateFlat(100, 60, 4, 4, 5)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => TSplineSurface3d.CreateFlat(100, 60, 65, 1)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => TSplineSurface3d.CreateFlat(200_000, 75, 1, 1)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => TSplineSurface3d.CreateFlat(60_001, 1, 1, 1)).Throws<NotSupportedException>();
        await Assert.That(TSplineSurface3d.CreateFlatGrid(60_001, 1, 1, 1).ControlPoints[^1].X).IsGreaterThan(100_000d);
    }

    [Test]
    public async Task Should_count_the_frame_and_check_both_line_counts_before_allocating_the_full_grid()
    {
        await Assert.That(() => TSplineSurface3d.CreateFlatGrid(0, 1, 1, 1)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => TSplineSurface3d.CreateFlatGrid(1, double.PositiveInfinity, 1, 1)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => TSplineSurface3d.CreateFlatGrid(1, 1, 0, 1)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => TSplineSurface3d.CreateFlatGrid(1, 1, 1, -1)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => TSplineSurface3d.CreateFlatGrid(1, 1, 1, 1, 2)).Throws<NotSupportedException>();
        await Assert.That(() => TSplineSurface3d.CreateFlatGrid(1, 1, 1, 1, 17)).Throws<NotSupportedException>();
        await Assert.That(() => TSplineSurface3d.CreateFlatGrid(1, 1, int.MaxValue, 1)).Throws<NotSupportedException>();
        await Assert.That(() => TSplineSurface3d.CreateFlatGrid(1, 1, 1, int.MaxValue)).Throws<NotSupportedException>();
        await Assert.That(() => TSplineSurface3d.CreateFlatGrid(1, 1, 1020, 1020, 5)).Throws<NotSupportedException>();
        await Assert.That(() => TSplineSurface3d.CreateFlatGrid(1, 1, 4082, 1, 15)).Throws<NotSupportedException>();
        var exact = TSplineSurface3d.CreateFlatGrid(1, 1, 4095, 1, 1);
        await Assert.That(exact.ControlPoints.Length).IsEqualTo(8192);
        await Assert.That(TSplineSurface3d.CreateFlatGrid(1, 1, 1, 1, 15).ControlPoints.Length).IsEqualTo(256);
    }

    [Test]
    public async Task Should_preserve_the_weighted_numerators_and_reject_unprojectable_controls()
    {
        var runs = TSplineSurface3d.CreateFlatGrid(1, 1, 1, 1, 1).Runs.ToArray();
        HomogeneousPoint3d[] net =
        [
            new(default, 1), new(new(1, 0, 0), 49),
            new(new(0, 1, 0), 1), new(new(1, 1, 2), 1)
        ];
        var surface = Read(net);
        // Dividing the second numerator by 49 and multiplying back loses one ulp.
        await Assert.That(surface.WeightedControls.SequenceEqual(net)).IsTrue();
        await Assert.That(surface.ControlPoints[1].X).IsEqualTo(1d / 49);
        await Assert.That(surface.Evaluate(.5, .5).OffsetFrom(new(2d / 52, 2d / 52, 2d / 52)).Length).IsLessThan(1e-15);
        await Assert.That(() => Read(net[..3])).Throws<ArgumentException>();
        foreach (var invalid in new HomogeneousPoint3d[]
        {
            new(default, 0), new(default, -1), new(default, double.PositiveInfinity),
            new(new(double.NaN, 0, 0), 1), new(new(double.MaxValue, 0, 0), .5),
            new(default, 2.2250738585072014e-308)
        })
        {
            net[1] = invalid;
            await Assert.That(() => Read(net)).Throws<ArgumentException>();
        }
        await Assert.That(surface.WeightedControls[1]).IsEqualTo(new HomogeneousPoint3d(new(1, 0, 0), 49));

        TSplineSurface3d Read(HomogeneousPoint3d[] controls) =>
            TSplineSurface3d.FromHomogeneous(1, 1, [0, 1], [0, 1], runs, controls);
    }

    [Test]
    public async Task Should_keep_the_split_flat_at_all_grid_stations_and_refuse_a_single_cell_merge()
    {
        var grid = TSplineSurface3d.CreateFlatGrid(100, 60, 4, 4);
        var split = grid.SplitCells([new(1.5, 1.5)]);
        var worst = 0d;
        for (var i = 0; i <= 16; i++)
            for (var j = 0; j <= 16; j++)
                worst = Math.Max(worst, Math.Abs(split.Evaluate(i / 4d, j / 4d).Z));
        await Assert.That(worst).IsLessThan(1e-12);
        await Assert.That(() => grid.MergeCells([new(.5, .5)])).Throws<ArgumentException>();
        await Assert.That(grid.GetCells().Length).IsEqualTo(16);
        await Assert.That(split.GetCells().Length).IsEqualTo(19);
    }
}
