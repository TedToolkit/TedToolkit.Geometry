// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class Bounds3dMayReachPointTests
{
    private static readonly Bounds3d Box = new(0, 0, 0, 10, 10, 10);

    // SolidCore extent3d.rs::tests::may_reach_point_rules_out_only_points_past_reach.
    [Test]
    [Arguments(5d, 5d, 5d, 0d, true)]
    [Arguments(11d, 5d, 5d, 1d, true)]
    [Arguments(11d + 1e-6, 5d, 5d, 1d, true)]
    [Arguments(11.1d, 5d, 5d, 1d, false)]
    [Arguments(5d, -1.1d, 5d, 1d, false)]
    [Arguments(5d, 5d, 12d, 1d, false)]
    [Arguments(10.9d, 10.9d, 10.9d, 1d, true)]
    public async Task Should_keep_points_until_an_axis_separates_them(double x, double y, double z, double reach, bool expected) =>
        await Assert.That(Box.MayReachPoint(new(x, y, z), reach)).IsEqualTo(expected);

    [Test]
    public async Task Should_keep_candidates_for_empty_bounds_and_out_of_range_inputs()
    {
        var far = new Point3d(50, 0, 0);
        var reversed = new Bounds3d(1, 0, 0, 0, 1, 1);
        var nonfinite = new Bounds3d(double.NaN, 0, 0, 10, 10, 10);
        await Assert.That(reversed.MayReachPoint(far, 1)).IsTrue();
        await Assert.That(Bounds3d.Empty.MayReachPoint(far, 1)).IsTrue();
        await Assert.That(nonfinite.MayReachPoint(far, 1)).IsTrue();
        await Assert.That(Box.MayReachPoint(new(double.NaN, 50, 0), 1)).IsTrue();
        await Assert.That(Box.MayReachPoint(new(double.PositiveInfinity, 0, 0), 1)).IsTrue();
        await Assert.That(Box.MayReachPoint(far, double.NaN)).IsTrue();
        await Assert.That(Box.MayReachPoint(far, -1)).IsTrue();
        await Assert.That(Box.MayReachPoint(new(1e101, 0, 0), 1)).IsTrue();
    }

    [Test]
    public async Task Should_scale_the_rounding_allowance_with_the_coordinates()
    {
        var translated = new Bounds3d(1e6, 0, 0, 1e6, 0, 0);
        await Assert.That(translated.MayReachPoint(new(1e6 + 1.5, 0, 0), .5)).IsTrue();
        await Assert.That(translated.MayReachPoint(new(1e6 + 1.6, 0, 0), .5)).IsFalse();
    }

    // SolidCore affine.rs::tests::point_may_reach_box_forwards_to_the_kernel.
    [Test]
    public async Task Should_keep_the_same_axis_bounds_when_using_portable_coordinates()
    {
        var minimum = new Coordinate3(0, 0, 0);
        var maximum = new Coordinate3(10, 10, 10);
        await Assert.That(TransformOperations.PointMayReachBox(minimum, maximum, new(11, 5, 5), 1)).IsTrue();
        await Assert.That(TransformOperations.PointMayReachBox(minimum, maximum, new(11.1, 5, 5), 1)).IsFalse();
        await Assert.That(TransformOperations.PointMayReachBox(minimum, maximum, new(5, 5, -2), 1)).IsFalse();
        await Assert.That(TransformOperations.PointMayReachBox(minimum, maximum, new(double.NaN, 5, 5), 1)).IsTrue();
        await Assert.That(TransformOperations.PointMayReachBox(maximum, minimum, new(50, 0, 0), 1)).IsTrue();
    }
}
