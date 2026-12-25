// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class Vector3dLeastTurnTests
{
    // SolidCore affine.rs::tests::the_least_turn_between_two_directions_is_about_their_cross_product.
    [Test]
    public async Task Should_use_the_cross_product_for_a_quarter_turn_and_a_repeatable_axis_for_parallel_directions()
    {
        await Assert.That(new Vector3d(1, 0, 0).TryGetLeastTurnTo(new(0, 2, 0), out var axis, out var angle)).IsTrue();
        await Assert.That(axis).IsEqualTo(new Vector3d(0, 0, 1));
        await Assert.That(angle).IsEqualTo(Math.PI / 2).Within(1e-15);

        await Assert.That(new Vector3d(0, 3, 0).TryGetLeastTurnTo(new(0, 1, 0), out axis, out angle)).IsTrue();
        await Assert.That(axis).IsEqualTo(new Vector3d(0, 0, -1));
        await Assert.That(angle).IsEqualTo(0d);
    }

    [Test]
    public async Task Should_choose_a_perpendicular_unit_axis_for_a_nearly_opposite_noncardinal_direction()
    {
        var from = new Vector3d(.36, .48, .8);
        var to = new Vector3d(-.36, -.48, -.800_000_000_000_000_2);
        await Assert.That(from.TryGetLeastTurnTo(to, out var axis, out var angle)).IsTrue();
        await Assert.That(angle).IsEqualTo(Math.PI).Within(1e-7);
        await Assert.That(axis.Dot(from)).IsEqualTo(0d).Within(1e-12);
        await Assert.That(axis.LengthSquared).IsEqualTo(1d).Within(1e-12);
    }

    [Test]
    public async Task Should_reject_zero_or_nonfinite_directions()
    {
        Vector3d zero = default;
        await Assert.That(zero.TryGetLeastTurnTo(new(0, 1, 0), out _, out _)).IsFalse();
        await Assert.That(new Vector3d(0, 1, 0).TryGetLeastTurnTo(new(double.NaN, 0, 0), out _, out _)).IsFalse();
        await Assert.That(new Vector3d(1e-200, 0, 0).TryGetLeastTurnTo(new(0, 1, 0), out _, out _)).IsFalse();
    }

    [Test]
    public async Task Should_forward_a_portable_turn_without_changing_the_axis_or_angle()
    {
        var from = new Coordinate3(0, 3, 0);
        await Assert.That(TransformOperations.TryGetTurnBetween(from, new(0, 1, 1e-10), out var axis, out var angle)).IsTrue();
        await Assert.That(axis).IsEqualTo(new Coordinate3(0, 0, -1));
        await Assert.That(angle).IsEqualTo(Math.Atan2(3e-10, 3)).Within(1e-16);
        await Assert.That(TransformOperations.TryGetTurnBetween(from, new(double.NaN, 0, 0), out _, out _)).IsFalse();
    }

    [Test]
    public async Task Should_round_the_reduced_atan2_result_as_the_pinned_kernel_does()
    {
        var from = new Vector3d(1, 0, 0);
        await Assert.That(from.TryGetLeastTurnTo(new(1, .015411376953125, 0), out var axis, out var angle)).IsTrue();
        await Assert.That(axis).IsEqualTo(new Vector3d(0, 0, 1));
        await Assert.That(BitConverter.DoubleToUInt64Bits(angle)).IsEqualTo(0x3F8F_8F5C_42EB_1403UL);

        await Assert.That(from.TryGetLeastTurnTo(new(-1, Math.ScaleB(1d, 61), 0), out _, out angle)).IsTrue();
        await Assert.That(BitConverter.DoubleToUInt64Bits(angle)).IsEqualTo(0x3FF9_21FB_5444_2D19UL);
    }
}
