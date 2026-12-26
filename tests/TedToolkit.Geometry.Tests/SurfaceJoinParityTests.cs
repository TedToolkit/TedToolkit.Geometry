// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays nurbs/srf_tool/p3.rs::a_join_keeps_both_pieces_when_their_knots_across_differ.

namespace TedToolkit.Geometry.Tests;

internal sealed class SurfaceJoinParityTests
{
    private static BSplineSurface Sample()
    {
        var net = new Point3d[20];
        for (var i = 0; i < 5; i++)
            for (var j = 0; j < 4; j++)
                net[i * 4 + j] = new Point3d(i, j, Math.Sin(i * .7 - j * .3));
        return new BSplineSurface(3, 2, net, [0, 0, 0, 0, .4, 1, 1, 1, 1], [0, 0, 0, .5, 1, 1, 1]);
    }

    [Test]
    [Arguments(SurfaceParameterAxis.U)]
    [Arguments(SurfaceParameterAxis.V)]
    public async Task A_join_keeps_both_pieces_when_their_knots_across_differ(SurfaceParameterAxis axis)
    {
        var source = Sample();
        var alongU = axis == SurfaceParameterAxis.U;
        var (a, b) = alongU ? source.SplitU(.4) : source.SplitV(.3);
        var left = alongU ? a.InsertKnotV(.5) : a.InsertKnotU(.5);
        var right = alongU ? b.InsertKnotV(.2) : b.InsertKnotU(.2);
        var joined = left.Join(right, axis, 1e-9);
        var cross = (alongU ? joined.KnotsV : joined.KnotsU).ToArray();
        await Assert.That(cross.Contains(.2)).IsTrue();
        await Assert.That(cross.Contains(.5)).IsTrue();
        await CheckGrid(source, joined);
    }

    [Test]
    [Arguments(SurfaceParameterAxis.U)]
    [Arguments(SurfaceParameterAxis.V)]
    public async Task A_mixed_pair_recovers_the_split_surface_and_unit_weights(SurfaceParameterAxis axis)
    {
        var source = Sample();
        var alongU = axis == SurfaceParameterAxis.U;
        var (a, b) = alongU ? source.SplitU(.4) : source.SplitV(.3);
        if (alongU)
            a = Rational(a, 1);
        else
            b = Rational(b, 1);
        var joined = a.Join(b, axis, 1e-9);
        await Assert.That(joined.ControlPointCountU).IsEqualTo(5);
        await Assert.That(joined.ControlPointCountV).IsEqualTo(4);
        await Assert.That(joined.Weights.Length).IsEqualTo(20);
        foreach (var weight in joined.Weights.ToArray())
            await Assert.That(weight).IsEqualTo(1d);
        await CheckGrid(source, joined);
    }

    [Test]
    public async Task Seam_averaging_uses_homogeneous_coordinates_and_translates_the_second_domain()
    {
        var a = new BSplineSurface(1, 1, [new(0, 0, 0), new(0, 2, 0), new(1, 0, 0), new(1, 2, 0)],
            [0, 0, 1, 1], [1, 1, 3, 3]);
        var b = new BSplineSurface(1, 1, [new(0, 6, 0), new(0, 8, 0), new(1, 6, 0), new(1, 8, 0)],
            [0, 0, 1, 1], [-1, -1, 2, 2]);
        var joined = Rational(a, 3).Join(b, SurfaceParameterAxis.V, -1);
        await Assert.That(joined.DomainV.End).IsEqualTo(6d);
        await Assert.That(joined.ControlPointCountV).IsEqualTo(3);
        await Assert.That(joined.Weights[1]).IsEqualTo(2d);
        await Assert.That(joined.Weights[2]).IsEqualTo(1d);
        await Assert.That(joined.Evaluate(0, 3)).IsEqualTo(new Point3d(0, 3, 0));
        await Assert.That(joined.Evaluate(1, 6)).IsEqualTo(new Point3d(1, 8, 0));
    }

    [Test]
    public async Task The_cross_grid_is_refused_when_different_domains_have_incompatible_counts()
    {
        var source = Sample();
        var first = source.SplitV(.3).Lower;
        await Assert.That(() => source.Join(first, SurfaceParameterAxis.U, 1e-9)).Throws<ArgumentException>();
    }

    [Test]
    [Arguments(SurfaceParameterAxis.U)]
    [Arguments(SurfaceParameterAxis.V)]
    public async Task Should_apply_the_rational_seam_budget_across_the_whole_compatible_net(SurfaceParameterAxis axis)
    {
        // The homogeneous defect is 1e-4, below 1e-3 but above
        // 1e-3 * wmin / (1 + pmax) after promotion of the plain patch.
        double[] k = [0, 0, 1, 1];
        var first = new BSplineSurface(1, 1, [new(0, 1000, 0), new(0, 1001.0001, 0),
            new(1, 1000, 0), new(1, 1001.0001, 0)], k, k);
        var second = new BSplineSurface(1, 1, [new(0, 1001.0001, 0), new(0, 1002, 0),
            new(1, 1001.0001, 0), new(1, 1002, 0)], k, k);
        if (axis == SurfaceParameterAxis.U)
            (first, second) = (first.SwapUV(), second.SwapUV());
        var mixed = Rational(first, 1).Join(second, axis, .001);
        var plain = first.Join(second, axis, .001);
        await Assert.That(mixed.Weights.Length).IsEqualTo(6);
        await Assert.That(plain.Weights.Length).IsEqualTo(0);
        await Assert.That(plain.ControlPoints.Length).IsEqualTo(4);
        var at = axis == SurfaceParameterAxis.U ? mixed.Evaluate(1, 0) : mixed.Evaluate(0, 1);
        await Assert.That(at.Y).IsEqualTo(1001.0001).Within(1e-10);
    }

    [Test]
    public async Task Should_keep_the_previous_pass_and_earlier_saved_row_when_the_next_row_refuses()
    {
        // p2.rs::remove_conditional_rows saves each accepted row before moving
        // to the next. Here one copy comes out, then row one blocks the next.
        double[] u = [0, 0, 1, 1];
        double[] v = [0, 0, 0, 1, 1, 1];
        var left = new BSplineSurface(1, 2,
            [new(0, 0, 0), new(0, .500001, 0), new(0, 1, 0), new(1, 0, 0), new(1, 0, 0), new(1, .25, 0)], u, v);
        var right = new BSplineSurface(1, 2,
            [new(0, 1, 0), new(0, 1.5, 0), new(0, 2, 0), new(1, .25, 0), new(1, .5, 0), new(1, 2, 0)], u, v);
        var joined = left.Join(right, SurfaceParameterAxis.V, 1e-5);
        await Assert.That(joined.ControlPointCountV).IsEqualTo(4);
        // p2.rs::remove_conditional_rows recovers 2 * .500001 - 0 on the left
        // and 2 * 1.5 - 2 on the right. Only rw[jj + 1] receives the blend.
        // With k = 1, compaction skips column two and keeps both saved sides.
        await Assert.That(joined.KnotsV.SequenceEqual([0d, 0, 0, 1, 2, 2, 2])).IsTrue();
        await Assert.That(joined.ControlPoints[0].Y).IsEqualTo(0d);
        await Assert.That(joined.ControlPoints[1].Y).IsEqualTo(1.000002).Within(1e-12);
        await Assert.That(joined.ControlPoints[2].Y).IsEqualTo(1.000001).Within(1e-12);
        await Assert.That(joined.ControlPoints[3].Y).IsEqualTo(2d);
        await Assert.That(joined.ControlPoints[5].Y).IsEqualTo(0d);
        await Assert.That(joined.ControlPoints[6].Y).IsEqualTo(.5);
        await Assert.That(joined.Evaluate(0, 1).Y).IsEqualTo(1.0000015).Within(1e-12);
        await Assert.That(joined.Evaluate(1, 1).Y).IsEqualTo(.25).Within(1e-12);
    }

    [Test]
    public async Task Should_retain_a_single_seam_knot_if_the_recovered_weights_exceed_the_kernel_limit()
    {
        double[] u = [0, 0, 1, 1];
        double[] v = [0, 0, 0, 1, 1, 1];
        var first = new BSplineSurface(1, 2,
            [new(0, 0, 0), new(0, .5, 0), new(0, 1, 0), new(1, 0, 0), new(1, .5, 0), new(1, 1, 0)], u, v);
        var second = new BSplineSurface(1, 2,
            [new(0, 1, 0), new(0, 1.5, 0), new(0, 2, 0), new(1, 1, 0), new(1, 1.5, 0), new(1, 2, 0)], u, v);
        // A first pass removes the shared endpoint. The second pass
        // would publish controls with weight 200, outside [.001, 100].
        var block = Rational(first, 200).Join(Rational(second, 200), SurfaceParameterAxis.V, 1e-8);
        var unit = Rational(first, 1).Join(Rational(second, 1), SurfaceParameterAxis.V, 1e-8);
        await Assert.That(block.ControlPointCountV).IsEqualTo(4);
        await Assert.That(block.Weights.ToArray().All(w => w == 200)).IsTrue();
        await Assert.That(unit.ControlPointCountV).IsEqualTo(3);
    }

    private static BSplineSurface Rational(BSplineSurface patch, double weight) =>
        new(patch.DegreeU, patch.DegreeV, patch.ControlPoints, patch.KnotsU, patch.KnotsV,
            Enumerable.Repeat(weight, patch.ControlPoints.Length).ToArray());

    private static async Task CheckGrid(BSplineSurface expected, BSplineSurface actual)
    {
        var maximum = 0d;
        for (var i = 0; i <= 10; i++)
            for (var j = 0; j <= 10; j++)
            {
                var u = i / 10d;
                var v = j / 10d;
                maximum = Math.Max(maximum, actual.Evaluate(u, v).OffsetFrom(expected.Evaluate(u, v)).Length);
            }
        await Assert.That(maximum).IsLessThan(1e-9);
    }
}
