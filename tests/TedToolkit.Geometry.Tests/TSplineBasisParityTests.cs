// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays solidcore-nurbs/src/tspline/tests.rs::{blending_functions_sum_to_one_with_t_junctions,
// derivatives_match_finite_differences,hostile_tspline_input_is_refused}.

namespace TedToolkit.Geometry.Tests;

internal sealed class TSplineBasisParityTests
{
    /// <summary>Checks all blending functions on the native 65 by 65 grid including the hidden frame and chart ends.</summary>
    [Test]
    public async Task Should_partition_the_short_row_without_projecting_the_weights()
    {
        var cage = ShortRow(1);
        var worst = 0d;
        for (var i = 0; i <= 64; i++)
            for (var j = 0; j <= 64; j++)
            {
                var sum = 0d;
                for (var k = 0; k < cage.ControlPoints.Length; k++)
                    sum += cage.EvaluateBlendingFunction(k, 1 + 4d * i / 64, 1 + 4d * j / 64);
                worst = Math.Max(worst, Math.Abs(sum - 1));
            }
        await Assert.That(worst).IsLessThan(1e-14);
        await Assert.That(cage.EvaluateBlendingFunction(0, 5, 5)).IsEqualTo(0d);

        // At the midpoint each unweighted linear product contributes 1/4,
        // while the projected weight of the upper-right control is 4/10.
        var rational = Quad(new(1, 0, 0), new(0, 1, 0), [1, 2, 3, 4]);
        for (var k = 0; k < 4; k++)
            await Assert.That(rational.EvaluateBlendingFunction(k, .5, .5)).IsEqualTo(.25);
        await Assert.That(rational.Evaluate(.5, .5).OffsetFrom(new(.6, .7, 0)).Length).IsLessThan(1e-14);
        await Assert.That(rational.TryEvaluateNormal(.5, .5, out var up)).IsTrue();
        await Assert.That(up).IsEqualTo(new Vector3d(0, 0, 1));
    }

    /// <summary>Replays the weighted derivative witness and checks the sign of its normal at the T-junction.</summary>
    [Test]
    public async Task Should_match_the_native_partial_stencil_and_orient_the_normal_on_the_weighted_junction()
    {
        var cage = ShortRow(9);
        const double h = 1e-6;
        var worst = 0d;
        for (var i = 0; i <= 17; i++)
            for (var j = 0; j <= 17; j++)
            {
                var u = 1.05 + (4.95 - 1.05) * i / 17;
                var v = 1.05 + (4.95 - 1.05) * j / 17;
                var (_, du, dv) = cage.EvaluateWithDerivatives(u, v);
                var first = cage.Evaluate(u + h, v).OffsetFrom(cage.Evaluate(u - h, v));
                var second = cage.Evaluate(u, v + h).OffsetFrom(cage.Evaluate(u, v - h));
                worst = Math.Max(worst, du.Subtract(first.Divide(2 * h)).Length);
                worst = Math.Max(worst, dv.Subtract(second.Divide(2 * h)).Length);
            }
        await Assert.That(worst).IsLessThan(1e-6);
        await Assert.That(cage.TryEvaluateNormal(3, 3, out var normal)).IsTrue();
        // Independent local basis recursion for the pin's seed 9 control net.
        var expected = new Vector3d(-.34362608024669583, .6562191436446898, .6717868356022775);
        await Assert.That(normal.Subtract(expected).Length).IsLessThan(1e-12);
    }

    /// <summary>Distinguishes the right limit at an interior knot from the left limit at each chart maximum.</summary>
    [Test]
    public async Task Should_choose_the_interior_span_independently_along_each_parameter()
    {
        // A full break in U separates the XY rectangle from a ZY rectangle.
        var broken = new TSplineSurface3d(1, 1, [0, 1, 1, 2], [0, 1], Grid(4, 2),
            [default, new(1, 0, 0), new(3, 0, 0), new(3, 0, 1),
             new(0, 1, 0), new(1, 1, 0), new(3, 1, 0), new(3, 1, 1)],
            [1, 1, 1, 1, 1, 1, 1, 1]);
        await Assert.That(broken.EvaluateBlendingFunction(1, 1, 0)).IsEqualTo(0d);
        await Assert.That(broken.EvaluateBlendingFunction(2, 1, 0)).IsEqualTo(1d);
        await Assert.That(broken.EvaluateBlendingFunction(6, 1, 1)).IsEqualTo(1d);
        await Assert.That(broken.EvaluateBlendingFunction(7, 2, 1)).IsEqualTo(1d);
        await Assert.That(broken.TryEvaluateNormal(double.BitDecrement(1), 1, out var before)).IsTrue();
        await Assert.That(before).IsEqualTo(new Vector3d(0, 0, 1));
        await Assert.That(broken.TryEvaluateNormal(1, 1, out var right)).IsTrue();
        await Assert.That(right).IsEqualTo(new Vector3d(-1, 0, 0));
        await Assert.That(broken.TryEvaluateNormal(2, 1, out var end)).IsTrue();
        await Assert.That(end).IsEqualTo(right);
    }

    /// <summary>Checks the strict cross-product length threshold and refusal of an overflowing square sum.</summary>
    [Test]
    public async Task Should_refuse_small_and_unrepresentable_normals_at_evaluable_points()
    {
        foreach (var station in new[] { 0d, double.BitDecrement(1e-9), 1e-9, double.BitIncrement(1e-9), 1e200 })
        {
            var cage = Quad(new(1, 0, 0), new(0, station, 0), [1, 1, 1, 1]);
            var ok = cage.TryEvaluateNormal(0, 0, out var normal);
            var expected = station == double.BitIncrement(1e-9);
            await Assert.That(ok).IsEqualTo(expected);
            await Assert.That(normal).IsEqualTo(expected ? new Vector3d(0, 0, 1) : default);
        }
    }

    /// <summary>Rejects nonfinite or inactive parameters and absent control indices through the public API.</summary>
    [Test]
    public async Task Should_refuse_parameters_before_reading_a_control()
    {
        var cage = ShortRow(1);
        foreach (var (u, v) in new[] { (double.NaN, 2d), (2, double.PositiveInfinity), (.5, 2), (2, 5.5) })
        {
            await Assert.That(() => cage.EvaluateBlendingFunction(0, u, v)).Throws<ArgumentOutOfRangeException>();
            await Assert.That(() => cage.TryEvaluateNormal(u, v, out _)).Throws<ArgumentOutOfRangeException>();
        }
        await Assert.That(() => cage.EvaluateBlendingFunction(51, 2, 2)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => cage.EvaluateBlendingFunction(-1, 2, 2)).Throws<ArgumentOutOfRangeException>();
    }

    private static TSplineSurface3d Quad(Point3d u, Point3d v, double[] weights) =>
        new(1, 1, [0, 1], [0, 1], Grid(2, 2), [default, u, v, u.Along(v.OffsetFrom(default), 1)], weights);

    private static TSplineSurface3d ShortRow(ulong seed)
    {
        var runs = Grid(7, 7);
        runs[10] = new(false, 3, 0, 3);
        double[] grid = [0, 1, 2, 3, 4, 5, 6];
        var points = new Point3d[46];
        var weights = new double[points.Length];
        for (var i = 0; i < points.Length; i++)
            points[i] = new(10 * Unit(), 10 * Unit(), 10 * Unit());
        for (var i = 0; i < points.Length; i++)
            weights[i] = .5 + Unit();
        return new(3, 3, grid, grid, runs, points, weights);

        double Unit()
        {
            seed = unchecked(seed * 6364136223846793005UL + 1442695040888963407UL);
            return (seed >> 11) / 9007199254740992d;
        }
    }

    private static TSplineRun[] Grid(int countU, int countV)
    {
        var runs = new TSplineRun[countU + countV];
        for (var i = 0; i < countU; i++)
            runs[i] = new(true, i, 0, countV - 1);
        for (var j = 0; j < countV; j++)
            runs[countU + j] = new(false, j, 0, countU - 1);
        return runs;
    }
}
