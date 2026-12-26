// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Checks the descending polynomial refinement in nurbs/srf_tool/p1.rs::insert_knots
// reached from nurbs/offset_field.rs::OffsetField::apply on a full, open knot vector.

namespace TedToolkit.Geometry.Tests;

internal sealed class OffsetFieldExteriorParityTests
{
    private static readonly double[] Open = [0, 1, 2, 3, 4, 5, 6, 7];
    private static readonly double[] Linear = [0, 0, 1, 1];

    [Test]
    [Arguments(2d, false)]
    [Arguments(5d, false)]
    [Arguments(4.5d, false)]
    [Arguments(2d, true)]
    [Arguments(5d, true)]
    [Arguments(4.5d, true)]
    public async Task Should_merge_a_copy_of_an_active_end_or_an_interior_station_in_either_axis(double knot, bool transpose)
    {
        var target = Panel(Open, transpose);
        var refined = Open.Append(knot).Order().ToArray();
        var source = Panel(refined, transpose);
        var field = source.CreateOffsetField([new(transpose ? new(0, 4) : new(4, 0), new(0, 0, 3))]);
        var result = field.Apply(target);
        await Assert.That((transpose ? result.KnotsV : result.KnotsU).SequenceEqual(refined)).IsTrue();
        await Assert.That(result.ActiveSurfaceBounds).IsEqualTo(target.ActiveSurfaceBounds);
        // The end blends each take the midpoint of two controls. An interior
        // 4.5 instead gives .25 P2 + .75 P3 and .75 P3 + .25 P4.
        double[] expected = knot switch
        {
            2 => [0, .5, 1, 2, 3, 4],
            5 => [0, 1, 2, 3, 3.5, 4],
            _ => [0, 1, 2, 2.75, 3.25, 4],
        };
        var points = (transpose ? result.SwapUV() : result).ControlPoints.ToArray();
        for (var i = 0; i < expected.Length; i++)
        {
            await Assert.That(points[2 * i]).IsEqualTo(new Point3d(expected[i], 0, i == 4 ? 3 : 0));
            await Assert.That(points[2 * i + 1]).IsEqualTo(new Point3d(expected[i], 1, 0));
        }
        if (knot is 2 or 5)
            await Assert.That(() => transpose ? target.InsertKnotsV([knot]) : target.InsertKnotsU([knot]))
                .Throws<ArgumentException>();
    }

    [Test]
    public async Task Should_refine_the_field_itself_up_to_full_multiplicity_at_both_active_ends()
    {
        var source = Panel(Open, false);
        var field = source.CreateOffsetField([new(new(1, 0), new(0, 0, 2)), new(new(3, 0), new(0, 0, 4))]);
        double[] repeated = [0, 1, 2, 2, 2, 3, 4, 5, 5, 5, 6, 7];
        var target = Panel(repeated, false);
        var replay = field.Apply(target);
        await Assert.That(replay.KnotsU.SequenceEqual(repeated)).IsTrue();
        // The zero numerator branch copies the next control on the repeat.
        double[] displacement = [0, 1, 1, 2, 0, 4, 2, 2, 0];
        var net = replay.ControlPoints.ToArray();
        for (var i = 0; i < displacement.Length; i++)
        {
            await Assert.That(net[2 * i]).IsEqualTo(new Point3d(i, 0, displacement[i]));
            await Assert.That(net[2 * i + 1]).IsEqualTo(new Point3d(i, 1, 0));
        }
    }

    [Test]
    public async Task Should_group_near_end_knots_and_refuse_a_fourth_copy_on_a_quadratic_net()
    {
        double[] full = [0, 1, 2, 2, 2, 3, 4, 5, 5, 5, 6, 7];
        var target = Panel(full, false);
        var nearby = (double[])full.Clone();
        nearby[4] += 1e-13;
        nearby[7] -= 1e-13;
        var field = Panel(nearby, false).CreateOffsetField([new(new(4, 0), new(0, 0, 3))]);
        var result = field.Apply(target);
        await Assert.That(result.KnotsU.SequenceEqual(full)).IsTrue();
        await Assert.That(result.ControlPoints[8].Z).IsEqualTo(3d);

        // Each input is valid on its own. Snapping a fourth nearby value
        // into a full receiving run would exceed the representable degree.
        foreach (var end in new[] { 2 + 1e-13, 5 - 1e-13 })
        {
            var extra = Panel(full.Append(end).Order().ToArray(), false).CreateOffsetField([]);
            await Assert.That(() => extra.Apply(target)).Throws<ArgumentException>();
        }
    }

    [Test]
    [Arguments(false, false)]
    [Arguments(false, true)]
    [Arguments(true, false)]
    [Arguments(true, true)]
    public async Task Should_align_a_full_quadratic_break_in_the_support_or_the_displacement(bool transpose, bool refineField)
    {
        double[] single = [0, 0, 0, 1, 1, 1];
        double[] split = [0, 0, 0, .5, .5, .5, 1, 1, 1];
        double[] x = [0, .5, 1, 1, 1.5, 2];
        var unbroken = Panel(single, transpose);
        var points = new Point3d[12];
        for (var i = 0; i < points.Length; i++)
            points[i] = new(x[i / 2], i % 2, i < 6 ? 0 : 3);
        var broken = BSplineSurface.FromControlNet(2, 1, points, split, Linear);
        if (transpose)
            broken = broken.SwapUV();

        // Insert all three copies in the polynomial field or in the target.
        // The quadratic bump with heights 0,2,0 has Bezier halves 0,1,1
        // and 1,1,0. The step is carried by the other input in each replay.
        var target = refineField ? broken : unbroken;
        var field = refineField ? unbroken.CreateOffsetField([Edit(1, 2)]) :
            broken.CreateOffsetField([Edit(3, 3), Edit(4, 3), Edit(5, 3)]);
        var replay = field.Apply(target);
        var result = transpose ? replay.SwapUV() : replay;
        await Assert.That(result.KnotsU.SequenceEqual(split)).IsTrue();
        await Assert.That(result.KnotsV.SequenceEqual(Linear)).IsTrue();
        await Assert.That(result.HasInteriorBreaks).IsTrue();
        var grid = result.ControlPoints.ToArray();
        for (var row = 0; row < 6; row++)
        {
            var step = row < 3 ? 0 : 3;
            var bump = refineField && row is > 0 and < 5 ? 1 : 0;
            await Assert.That(grid[2 * row]).IsEqualTo(new Point3d(x[row], 0, step + bump));
            await Assert.That(grid[2 * row + 1]).IsEqualTo(new Point3d(x[row], 1, refineField ? step : 0));
        }
        var left = result.EvaluateWithDerivatives(.5, .25, SplineKnotSide.Left, SplineKnotSide.Right).Point;
        var right = result.EvaluateWithDerivatives(.5, .25, SplineKnotSide.Right, SplineKnotSide.Right).Point;
        await Assert.That(left.Z).IsEqualTo(refineField ? .75 : 0);
        await Assert.That(right.Z).IsEqualTo(refineField ? 3.75 : 2.25);
        await Assert.That(unbroken.HasInteriorBreaks).IsFalse();
        await Assert.That(() => unbroken.InsertKnotsU([.5, .5, .5])).Throws<ArgumentException>();

        SurfaceControlPointOffset Edit(int row, double height) =>
            new(transpose ? new(0, row) : new(row, 0), new(0, 0, height));
    }

    [Test]
    [Arguments(1.5)]
    [Arguments(5.5)]
    [Arguments(6.5)]
    public async Task Should_refuse_a_station_strictly_beyond_an_active_end_in_either_replay_order(double station)
    {
        var original = Panel(Open, false);
        var exterior = Panel(Open.Append(station).Order().ToArray(), false);
        var a = original.CreateOffsetField([]);
        var b = exterior.CreateOffsetField([]);
        await Assert.That(() => a.Apply(exterior)).Throws<ArgumentException>();
        await Assert.That(() => b.Apply(original)).Throws<ArgumentException>();
        await Assert.That(original.KnotsU.SequenceEqual(Open)).IsTrue();
    }

    private static BSplineSurface Panel(double[] knots, bool transpose)
    {
        var points = new Point3d[2 * (knots.Length - 3)];
        for (var i = 0; i < points.Length; i++)
            points[i] = new(i / 2, i % 2, 0);
        var surface = BSplineSurface.CreateUnclamped(2, 1, points, knots, Linear);
        return transpose ? surface.SwapUV() : surface;
    }
}
