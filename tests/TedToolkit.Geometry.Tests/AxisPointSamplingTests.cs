// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

namespace TedToolkit.Geometry.Tests;

internal sealed class AxisPointSamplingTests
{
    [Test]
    [Arguments(4d, 5.5, -1d)]
    [Arguments(-4d, .5, 1d)]
    [Arguments(1e308, 5.5, -1d)]
    public async Task Should_sample_the_pinned_ring_in_directed_quarter_turns(double direction, double height, double sense)
    {
        // SolidCore's tests/axial_common_axis.rs::points_round_an_axis_lie_at_its_radius_and_level.
        var axis = new Line3d(new(1, 2, 3), new(0, 0, direction));
        var samples = AxisPointQueries.SamplePointsAroundAxis(axis, 2.5, 6, 4);
        await Assert.That(samples).IsNotNull();
        var actual = samples!;
        await Assert.That(actual.Length).IsEqualTo(4);
        Point3d[] expected = [new(1, 8, height), new(1 + 6 * sense, 2, height),
            new(1, -4, height), new(1 - 6 * sense, 2, height)];
        for (var i = 0; i < actual.Length; i++)
            await Assert.That(actual[i].OffsetFrom(expected[i]).Length).IsEqualTo(0).Within(1e-12);
    }

    [Test]
    public async Task Should_use_the_world_z_reference_for_a_y_axis_and_accept_signed_radius()
    {
        var axis = new Line3d(default, new(0, 3, 0));
        var samples = AxisPointQueries.SamplePointsAroundAxis(axis, -2, -3, 4);
        await Assert.That(samples).IsNotNull();
        Point3d[] expected = [new(0, -2, -3), new(-3, -2, 0), new(0, -2, 3), new(3, -2, 0)];
        for (var i = 0; i < expected.Length; i++)
            await Assert.That(samples![i].OffsetFrom(expected[i]).Length).IsEqualTo(0).Within(1e-12);

        var center = new Point3d(0, -2, 0);
        await Assert.That(AxisPointQueries.SamplePointsAroundAxis(axis, -2, 0, 3)).IsEquivalentTo(new[] { center, center, center });
        await Assert.That(AxisPointQueries.SamplePointsAroundAxis(axis, -2, 3, 0)!.Length).IsEqualTo(0);
    }

    [Test]
    public async Task Should_refuse_unusable_axis_counts_and_positions()
    {
        var axis = new Line3d(default, new(0, 0, 1));
        await Assert.That(AxisPointQueries.SamplePointsAroundAxis(default, 1, 2, 4)).IsNull();
        await Assert.That(AxisPointQueries.SamplePointsAroundAxis(new(default, new(0, 0, 1e-13)), 1, 2, 4)).IsNull();
        await Assert.That(AxisPointQueries.SamplePointsAroundAxis(axis, 1, 2, -1)).IsNull();
        await Assert.That(AxisPointQueries.SamplePointsAroundAxis(axis, 1, 2, int.MaxValue)).IsNull();
        await Assert.That(AxisPointQueries.SamplePointsAroundAxis(axis, double.NaN, 2, 4)).IsNull();
        await Assert.That(AxisPointQueries.SamplePointsAroundAxis(axis, 1, double.PositiveInfinity, 4)).IsNull();
        await Assert.That(AxisPointQueries.SamplePointsAroundAxis(axis with { Origin = new(0, double.MaxValue, 0) },
            1, double.MaxValue, 4)).IsNull();
    }
}
