// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore surface_cvs/edit.rs::edit_faces and tests/face_cvs.rs::carried_strip.

namespace TedToolkit.Geometry.Tests;

internal sealed class SurfaceConstrainedRefitParityTests
{
    [Test]
    public async Task Should_keep_the_actual_knots_and_controls_of_a_held_pair_and_the_other_two_corners()
    {
        var tip = Math.BitIncrement(.5);
        var source = Bent().InsertKnotV(tip);
        var held = SurfaceBoundarySides.MinimumU | SurfaceBoundarySides.MaximumU;
        var (fit, bound) = source.RefitWithHeldBoundaries(1, 3, 1, 2, held, 100);
        var patch = fit ?? throw new InvalidOperationException();
        await Assert.That(patch.ActiveSurfaceBounds).IsEqualTo(source.ActiveSurfaceBounds);
        await Assert.That(patch.KnotsV[4]).IsEqualTo(tip);
        await Assert.That(patch.ControlPoints[..5].SequenceEqual(source.ControlPoints[..5])).IsTrue();
        await Assert.That(patch.ControlPoints[^5..].SequenceEqual(source.ControlPoints[^5..])).IsTrue();
        await Assert.That(bound).IsGreaterThan(.01);
        await Assert.That(bound).IsEqualTo(source.GetCertifiedDeviationBound(patch));
        var rejected = source.RefitWithHeldBoundaries(1, 3, 1, 2, held, Math.BitDecrement(bound));
        await Assert.That(rejected.Surface).IsNull();
        await Assert.That(rejected.DeviationBound).IsEqualTo(bound);
        var atLimit = source.RefitWithHeldBoundaries(1, 3, 1, 2, held, bound);
        await Assert.That(atLimit.Surface).IsNotNull();
    }

    [Test]
    public async Task Should_hold_all_rows_after_raising_and_refining_in_both_directions()
    {
        var source = Bent();
        var (fit, bound) = source.RefitWithHeldBoundaries(5, 4, 2, 3, SurfaceBoundarySides.All, 1e-8);
        var patch = fit ?? throw new InvalidOperationException();
        var whole = source.ElevateDegreeU(5).ElevateDegreeV(4).InsertKnotU(1).InsertKnotsV([1d / 3, 2d / 3]);
        await Assert.That(bound).IsLessThan(1e-8);
        await Assert.That(patch.KnotsU.SequenceEqual(whole.KnotsU)).IsTrue();
        await Assert.That(patch.KnotsV.SequenceEqual(whole.KnotsV)).IsTrue();
        for (var i = 0; i < patch.ControlPointCountU; i++)
            for (var j = 0; j < patch.ControlPointCountV; j++)
            {
                if (i > 0 && j > 0 && i < patch.ControlPointCountU - 1 && j < patch.ControlPointCountV - 1)
                    continue;
                var index = i * patch.ControlPointCountV + j;
                await Assert.That(patch.ControlPoints[index]).IsEqualTo(whole.ControlPoints[index]);
            }
    }

    [Test]
    public async Task Should_certify_the_installed_chart_after_replaying_a_neighbors_knot_plan()
    {
        var source = Bent();
        double[] u = [0, 0, 0, 0, .75, 2, 2, 2, 2];
        double[] v = [0, 0, 0, 0, .5, 1, 1, 1, 1];
        var (result, bound) = source.RefitWithHeldBoundaries(3, 3, u, v, SurfaceBoundarySides.MinimumU, 100);
        var fit = result ?? throw new InvalidOperationException();
        var uniform = source.RefitUniform(3, 3, 2, 2);
        var edge = source.GetHeldBoundary(SurfaceBoundarySides.MinimumU, 3, v) ?? throw new InvalidOperationException();
        await Assert.That(fit.ControlPoints[..5].SequenceEqual(edge.ControlPoints)).IsTrue();
        await Assert.That(fit.ControlPoints[5..].SequenceEqual(uniform.ControlPoints[5..])).IsTrue();
        await Assert.That(fit.KnotsU.SequenceEqual(u)).IsTrue();
        await Assert.That(bound).IsEqualTo(source.GetCertifiedDeviationBound(fit));
        await Assert.That(bound).IsGreaterThan(.01);
        var small = source.RefitWithHeldBoundaries(3, 3, u, v, SurfaceBoundarySides.MinimumU, .001);
        await Assert.That(small.Surface).IsNull();
        await Assert.That(small.DeviationBound).IsEqualTo(bound);
    }

    [Test]
    public async Task Should_refuse_a_missing_held_space_and_a_shared_vector_that_would_shift_a_held_knot()
    {
        var patch = Bent();
        var side = SurfaceBoundarySides.MinimumU;
        await Assert.That(() => patch.RefitWithHeldBoundaries(3, 2, 1, 1, side, 100)).Throws<NotSupportedException>();
        await Assert.That(patch.RefitWithHeldBoundaries(3, 2, 1, 1, SurfaceBoundarySides.MinimumV, 100).Surface).IsNotNull();
        var own = Math.BitIncrement(.5);
        var refined = patch.InsertKnotV(own);
        double[] u = [0, 0, 0, 0, 2, 2, 2, 2];
        double[] v = [0, 0, 0, 0, .5, 1, 1, 1, 1];
        await Assert.That(() => refined.RefitWithHeldBoundaries(3, 3, u, v, side, 100)).Throws<NotSupportedException>();
        v[4] = own;
        var preserved = refined.RefitWithHeldBoundaries(3, 3, u, v, side, 100);
        await Assert.That(preserved.Surface!.KnotsV[4]).IsEqualTo(own);
    }

    [Test]
    public async Task Should_enforce_the_actual_sample_and_patch_counts_and_refuse_moving_or_lost_knots()
    {
        var patch = Bent();
        var side = SurfaceBoundarySides.None;
        await Assert.That(() => patch.RefitWithHeldBoundaries(3, 3, 254, 254, side, 1)).Throws<ArgumentException>()
            .WithMessageMatching("*sample*");
        var cuts = Enumerable.Range(1, 256).Select(i => i / 257d).ToArray();
        var dense = patch.InsertKnotsU(cuts).InsertKnotsV(cuts);
        await Assert.That(() => dense.RefitWithHeldBoundaries(1, 1, 1, 1, side, 10)).Throws<ArgumentException>()
            .WithMessageMatching("*certificate*");

        double[] v = [0, 0, 1, 1];
        await Assert.That(() => patch.RefitWithHeldBoundaries(1, 1, [0, 0, .5, .5 + 1e-9, 2, 2], v, side, 10))
            .Throws<ArgumentException>().WithMessageMatching("*fixup*");
        await Assert.That(() => patch.RefitWithHeldBoundaries(1, 1, [0, 0, 1, 1], v, side, 10)).Throws<ArgumentException>();
        await Assert.That(() => patch.RefitWithHeldBoundaries(1, 1, 1, 1, side, 0)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => patch.RefitWithHeldBoundaries(1, 1, 1, 1, side, double.NaN)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => patch.RefitWithHeldBoundaries(1, 1, 1, 1, side, 1, new(true))).Throws<OperationCanceledException>();
    }

    private static BSplineSurface Bent()
    {
        var controls = new Point3d[16];
        for (var i = 0; i < 4; i++)
            for (var j = 0; j < 4; j++)
                controls[4 * i + j] = new(i, j, (i - 1.5) * (j - 1.5) * .25 + (i == 1 && j == 2 ? .5 : 0));
        return new(3, 3, controls, [0, 0, 0, 0, 2, 2, 2, 2], [0, 0, 0, 0, 1, 1, 1, 1]);
    }
}
