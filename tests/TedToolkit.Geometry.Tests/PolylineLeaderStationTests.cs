// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// cad-geom/src/polyline.rs::polyline_fraction_and_point_measure_by_length.

namespace TedToolkit.Geometry.Tests;

internal sealed class PolylineLeaderStationTests
{
    [Test]
    public async Task Should_preserve_the_picked_station_by_travel_distance_after_a_profile_edit()
    {
        var edge = new Polyline3d([default, new(10, 0, 0), new(10, 30, 0)]);
        var fraction = edge.GetNearestLengthFraction(new(12, 10, 5));
        await Assert.That(fraction).IsEqualTo(.5);
        await Assert.That(edge.GetPointAtLengthFraction(fraction!.Value)).IsEqualTo(new Point3d(10, 10, 0));
        await Assert.That(edge.GetNearestLengthFraction(new(-5, 1, 0))).IsEqualTo(0d);
        await Assert.That(edge.GetPointAtLengthFraction(2)).IsEqualTo(edge.Points[^1]);
        await Assert.That(edge.WithPoint(2, new(10, 70, 0)).GetPointAtLengthFraction(.5)).IsEqualTo(new Point3d(10, 30, 0));
    }

    [Test]
    public async Task Should_use_the_first_equidistant_span_and_skip_repeated_sites()
    {
        var edge = new Polyline3d([default, default, new(0, 0, 4), new(0, 0, 4), default]);
        await Assert.That(edge.GetNearestLengthFraction(new(1, 0, 2))).IsEqualTo(.25);
        await Assert.That(edge.GetPointAtLengthFraction(-1)).IsEqualTo(default(Point3d));
        await Assert.That(edge.GetPointAtLengthFraction(.75)).IsEqualTo(new Point3d(0, 0, 2));
    }

    [Test]
    public async Task Should_keep_a_representable_match_after_a_distant_segment_overflows_its_squared_gap()
    {
        var path = new Polyline3d([default, new(1e154, 0, 0), new(2e154, 0, 0), new(3e154, 0, 0)]);
        await Assert.That(path.GetNearestLengthFraction(new(3e154, 0, 0))).IsEqualTo(1d);
    }

    [Test]
    public async Task Should_decline_a_stationary_chain_and_nonfinite_input()
    {
        var still = new Polyline3d([new(1, 1, 1), new(1, 1, 1)]);
        await Assert.That(still.GetNearestLengthFraction(default)).IsNull();
        await Assert.That(still.GetPointAtLengthFraction(.5)).IsNull();
        var edge = new Polyline3d([default, new(0, 2, 1)]);
        await Assert.That(edge.GetPointAtLengthFraction(double.NaN)).IsNull();
        await Assert.That(edge.GetNearestLengthFraction(new(0, double.PositiveInfinity, 0))).IsNull();
    }
}
