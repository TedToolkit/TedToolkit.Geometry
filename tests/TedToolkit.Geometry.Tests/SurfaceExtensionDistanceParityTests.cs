// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays surface/extend/tests.rs::curvature_s_bound_does_not_grow_with_the_rows_across_the_side,
// a_side_is_uniform_where_one_step_makes_one_distance_on_every_row and extend/uniform.rs::tests.

namespace TedToolkit.Geometry.Tests;

internal sealed class SurfaceExtensionDistanceParityTests
{
    private static readonly double[] Linear = [0, 0, 1, 1];
    private static readonly double[] Quadratic = [0, 0, 0, 1, 1, 1];
    private const SurfaceBoundarySides Right = SurfaceBoundarySides.MaximumU;

    [Test]
    [Arguments(1d)]
    [Arguments(5d)]
    [Arguments(10d)]
    [Arguments(22d)]
    [Arguments(40d)]
    public async Task Should_reach_each_curvature_distance_on_the_ten_row_cubic(double distance)
    {
        var sheet = Strip(10);
        var result = sheet.ExtendBoundaryByCertifiedDistance(distance, Right, CertifiedSurfaceContinuation.Curvature);
        await Assert.That(result.Status).IsEqualTo(CertifiedSurfaceExtensionStatus.Extended);
        var length = result.Length!.Value;
        var allowance = Math.Max(distance * 1e-9, length.Truncation + length.Rounding);
        await Assert.That(length.Converged).IsTrue();
        await Assert.That(length.Lower).IsGreaterThanOrEqualTo(distance - allowance);
        await Assert.That(length.Upper).IsLessThanOrEqualTo(distance + allowance);
        await Assert.That(length.Truncation).IsLessThanOrEqualTo(distance * 1e-9);
        await Assert.That(length.Rounding).IsLessThanOrEqualTo(distance * 1e-6);
        await Assert.That(result.MaximumConstructionError!.Value).IsLessThanOrEqualTo(distance * 1e-6);
        await Assert.That(sheet.IsExtensionDistanceUniform(Right)).IsTrue();
        await Assert.That(sheet.IsExtensionDistanceUniform(SurfaceBoundarySides.MinimumV)).IsTrue();
    }

    [Test]
    public async Task Should_keep_the_curvature_enclosure_local_to_each_translated_row()
    {
        var few = Strip(2).ExtendBoundaryByCertifiedDistance(10, Right, CertifiedSurfaceContinuation.Curvature);
        var many = Strip(10).ExtendBoundaryByCertifiedDistance(10, Right, CertifiedSurfaceContinuation.Curvature);
        var bound = few.MaximumConstructionError!.Value;
        await Assert.That(bound).IsGreaterThan(0);
        await Assert.That(many.MaximumConstructionError!.Value).IsLessThanOrEqualTo(bound);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_separate_the_midpoint_certificate_from_the_whole_side_on_a_loft(bool varying)
    {
        var source = new BSplineSurface(2, 1,
            [new(0, 0, 0), new(0, 0, 1), new(.5, 0, 0), new(.5, 0, 1), new(1, 1, 0), new(1, varying ? 2 : 1, 1)],
            Quadratic, Linear);
        var result = source.ExtendBoundaryByCertifiedDistance(.5, Right);
        var surface = result.Surface ?? throw new InvalidOperationException();
        await Assert.That(source.IsExtensionDistanceUniform(Right)).IsEqualTo(!varying);
        await Assert.That(result.Status).IsEqualTo(CertifiedSurfaceExtensionStatus.Extended);
        var low = 0d;
        var high = 0d;
        foreach (var v in new[] { .1, .25, .5, .75, .9 })
        {
            var length = surface.GetLengthAcrossSide(Right, new(0, v - .0625, 1, v + .0625));
            await Assert.That(length.Converged).IsTrue();
            var midpoint = double.Lerp(length.Lower, length.Upper, .5);
            if (!varying || v == .5)
                await Assert.That(midpoint).IsEqualTo(.5).Within(1e-6);
            if (v == .1)
                low = midpoint;
            if (v == .9)
                high = midpoint;
        }
        if (varying)
            await Assert.That(Math.Abs(high - low)).IsGreaterThan(.001);
    }

    [Test]
    public async Task Should_allow_proportional_rational_weights_and_refuse_a_slanted_or_reweighted_row()
    {
        BSplineSurface Arc(double shift, double weight) => new(2, 1,
            [new(2, 0, 0), new(2 + shift, 0, 4), new(2, 2, 0), new(2 + shift, 2, 4), new(0, 2, 0), new(shift, 2, 4)],
            Quadratic, Linear, [1, 2, .5, weight, 1, 2]);

        foreach (var side in new[] { SurfaceBoundarySides.MinimumU, Right, SurfaceBoundarySides.MinimumV, SurfaceBoundarySides.MaximumV })
        {
            await Assert.That(Arc(0, 1).IsExtensionDistanceUniform(side)).IsTrue();
            await Assert.That(Arc(1, 1).IsExtensionDistanceUniform(side)).IsFalse();
            await Assert.That(Arc(0, Math.BitIncrement(1d)).IsExtensionDistanceUniform(side)).IsFalse();
        }
    }

    [Test]
    public async Task Should_preserve_subtraction_tails_and_reject_a_one_ulp_warp()
    {
        BSplineSurface StripAt(double z) => new(1, 1,
            [new(.1, .7, -1), new(.3, .2, -1), new(.1, .7, 1), new(.3, .2, z)], Linear, Linear);
        // The difference from -1 to the next double above 1 rounds to 2.
        var regular = StripAt(1);
        var skew = StripAt(Math.BitIncrement(1d));
        await Assert.That(regular.IsExtensionDistanceUniform(Right)).IsTrue();
        await Assert.That(skew.IsExtensionDistanceUniform(Right)).IsFalse();
        await Assert.That(() => regular.IsExtensionDistanceUniform(SurfaceBoundarySides.All))
            .Throws<ArgumentOutOfRangeException>();
    }

    [Test]
    [Arguments(0, true)]
    [Arguments(220, true)]
    [Arguments(-220, true)]
    [Arguments(260, false)]
    [Arguments(-250, false)]
    public async Task Should_observe_the_range_of_the_four_factor_homogeneous_proof(int exponent, bool proved)
    {
        // Common weight scaling leaves the net's Cartesian points and every weight
        // cross-product unchanged in ratio. At the extremes only the fourth factor
        // overflows or falls below the exact product floor (2^-968).
        var w = Math.ScaleB(1d, exponent);
        var net = new BSplineSurface(2, 1,
            [new(2, 0, 0), new(2, 0, 4), new(2, 2, 0), new(2, 2, 4), new(0, 2, 0), new(0, 2, 4)],
            Quadratic, Linear, [w, 2 * w, w / 2, w, w, 2 * w]);
        await Assert.That(net.IsExtensionDistanceUniform(Right)).IsEqualTo(proved);
    }

    private static BSplineSurface Strip(int count)
    {
        Point3d[] points = new Point3d[4 * count];
        var v = new double[count + 2];
        for (var j = 0; j < count; j++)
        {
            var z = 120d * j / (count - 1);
            points[j] = new(0, 0, z);
            points[count + j] = new(30, 8, z);
            points[2 * count + j] = new(60, -4, z);
            points[3 * count + j] = new(100, 2.4, z);
            v[j + 1] = (double)j / (count - 1);
        }
        v[^1] = 1;
        return new(3, 1, points, [0, 0, 0, 0, 1, 1, 1, 1], v);
    }
}
