// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts cad-geom/src/vector.rs::select_tests at the pinned SolidCore revision.

namespace TedToolkit.Geometry.Tests;

internal sealed class DirectionalReachParityTests
{
    private static readonly Vector3d X = new(1, 0, 0);
    private static readonly Vector3d Y = new(0, 1, 0);
    private static readonly Vector3d Z = new(0, 0, 1);

    [Test]
    public async Task Should_measure_direction_from_the_first_point_to_the_second_at_their_own_scale()
    {
        await Assert.That(DirectionalReach.TryGetDirection(new(1, 2, 3), new(1, 2, 7), out var vertical)).IsTrue();
        await Assert.That(vertical).IsEqualTo(Z);
        await Assert.That(DirectionalReach.TryGetDirection(default, new(-3, 4, 0), out var diagonal)).IsTrue();
        await Assert.That(Math.Abs(diagonal.X + .6)).IsLessThan(1e-15);
        await Assert.That(Math.Abs(diagonal.Y - .8)).IsLessThan(1e-15);
        await Assert.That(diagonal.Z).IsEqualTo(0d);

        await Assert.That(DirectionalReach.TryGetDirection(new(5, 5, 5), new(5, 5, 5), out _)).IsFalse();
        await Assert.That(DirectionalReach.TryGetDirection(default, new(double.NaN, 0, 1), out _)).IsFalse();
        await Assert.That(DirectionalReach.TryGetDirection(default, new(double.Epsilon, 0, 0), out var tiny)).IsTrue();
        await Assert.That(tiny).IsEqualTo(X);
        await Assert.That(DirectionalReach.TryGetDirection(default, new(double.MaxValue, double.MaxValue, 0), out var huge)).IsTrue();
        await Assert.That(Math.Abs(huge.X - Math.Sqrt(.5))).IsLessThan(1e-15);
        await Assert.That(huge.Y).IsEqualTo(huge.X);
    }

    [Test]
    public async Task Should_keep_the_first_vertex_attaining_the_greatest_signed_projection()
    {
        Point3d[] points = [new(0, 0, 8), new(100, 60, 8), new(10, -5, 2)];
        await Assert.That(DirectionalReach.TryMeasure(points, Z, out var up)).IsTrue();
        await Assert.That(up).IsEqualTo(new DirectionalReach(2, 8, points[0]));
        await Assert.That(DirectionalReach.TryMeasure(points, new(0, 0, -1), out var down)).IsTrue();
        await Assert.That(down).IsEqualTo(new DirectionalReach(-8, -2, points[2]));
        await Assert.That(DirectionalReach.TryMeasure(points, X, out var horizontal)).IsTrue();
        await Assert.That(horizontal.AtFar).IsEqualTo(points[1]);
        await Assert.That(DirectionalReach.TryMeasure([], X, out _)).IsFalse();
        await Assert.That(DirectionalReach.TryMeasure([new(double.PositiveInfinity, 0, 0)], X, out _)).IsFalse();
        await Assert.That(DirectionalReach.TryMeasure([points[0], new(0, double.NaN, 1)], Z, out _)).IsFalse();
    }

    [Test]
    public async Task Should_reach_both_extremes_independently_of_the_circle_seam()
    {
        Point3d[] seams = [new(10, 0, 0), new(0, -10, 0), new(-6, 8, 0)];
        foreach (var seam in seams)
        {
            await Assert.That(DirectionalReach.TryMeasureArc(default, Z, 10, Math.Tau, seam, seam, seam, X, 1e-9, out var r)).IsTrue();
            await Assert.That(Math.Abs(r.Far - 10)).IsLessThan(1e-12);
            await Assert.That(Math.Abs(r.Near + 10)).IsLessThan(1e-12);
            await Assert.That(Math.Abs(r.AtFar.X - 10)).IsLessThan(1e-12);
            await Assert.That(Math.Abs(r.AtFar.Y)).IsLessThan(1e-12);
        }

        Point3d center = new(0, 0, 4), top = new(0, 10, 4), bottom = new(0, -10, 4);
        Vector3d direction = new(Math.Sqrt(3) / 2, 0, .5);
        await Assert.That(DirectionalReach.TryMeasureArc(center, Z, 10, Math.Tau, top, top, bottom, direction, 1e-9, out var tilted)).IsTrue();
        await Assert.That(Math.Abs(tilted.Far - (2 + 10 * Math.Sqrt(3) / 2))).IsLessThan(1e-12);
        await Assert.That(DirectionalReach.TryMeasureArc(center, Z, 10, Math.Tau, top, top, bottom, Z, 1e-9, out var axial)).IsTrue();
        await Assert.That(axial).IsEqualTo(new DirectionalReach(4, 4, top));
    }

    [Test]
    public async Task Should_choose_the_arc_from_its_midpoint_and_keep_only_extrema_on_that_sweep()
    {
        const double quarter = Math.PI / 2;
        var half = 10 * Math.Sqrt(.5);
        Point3d east = new(10, 0, 0), west = new(-10, 0, 0), north = new(0, 10, 0), south = new(0, -10, 0);
        Point3d mid = new(half, half, 0);
        Vector3d diagonal = new(Math.Sqrt(.5), Math.Sqrt(.5), 0);
        foreach (var (a, b) in new[] { (east, north), (north, east) })
        {
            await Assert.That(DirectionalReach.TryMeasureArc(default, Z, 10, quarter, a, b, mid, diagonal, 1e-9, out var r)).IsTrue();
            await Assert.That(Math.Abs(r.Far - 10)).IsLessThan(1e-12);
            await Assert.That(Math.Abs(r.Near - half)).IsLessThan(1e-12);
            await Assert.That(Math.Abs(r.AtFar.X - half)).IsLessThan(1e-12);
            await Assert.That(Math.Abs(r.AtFar.Y - half)).IsLessThan(1e-12);
            await Assert.That(DirectionalReach.TryMeasureArc(default, Z, 10, quarter, a, b, mid, new(-1, 0, 0), 1e-9, out var back)).IsTrue();
            await Assert.That(Math.Abs(back.Far)).IsLessThan(1e-12);
            await Assert.That(Math.Abs(back.Near + 10)).IsLessThan(1e-12);
        }

        await Assert.That(DirectionalReach.TryMeasureArc(default, Z, 10, Math.PI, east, west, north, Y, 1e-9, out var upper)).IsTrue();
        await Assert.That(Math.Abs(upper.Far - 10)).IsLessThan(1e-12);
        await Assert.That(Math.Abs(upper.Near)).IsLessThan(1e-12);
        await Assert.That(DirectionalReach.TryMeasureArc(default, Z, 10, Math.PI, east, west, south, Y, 1e-9, out var lower)).IsTrue();
        await Assert.That(Math.Abs(lower.Far)).IsLessThan(1e-12);
        await Assert.That(Math.Abs(lower.Near + 10)).IsLessThan(1e-12);
        await Assert.That(DirectionalReach.TryMeasureArc(default, Z, 10, quarter, east, west, mid, X, 1e-9, out _)).IsFalse();
    }

    [Test]
    public async Task Should_distinguish_a_whole_turn_from_a_short_arc_and_refuse_degenerate_data()
    {
        Point3d a = new(10, 0, 0), b = new(0, 10, 0);
        // Only a full turn can dispense with an authored midpoint and second end.
        await Assert.That(DirectionalReach.TryMeasureArc(default, Z, 10, Math.Tau - 5e-13, a, b, default, X, 0, out var full)).IsTrue();
        await Assert.That(Math.Abs(full.Near + 10)).IsLessThan(1e-12);
        await Assert.That(DirectionalReach.TryMeasureArc(default, Z, 10, Math.Tau - 2e-12, a, b, default, X, 0, out _)).IsFalse();
        await Assert.That(DirectionalReach.TryMeasureArc(default, Z, 10, Math.Tau, new(0, 0, 10), b, default, X, 0, out _)).IsFalse();
        await Assert.That(DirectionalReach.TryMeasureArc(default, Z, 10, Math.Tau, new(1e-13, 0, 1), b, default, X, 0, out _)).IsFalse();
        await Assert.That(DirectionalReach.TryMeasureArc(default, Z, 0, Math.Tau, a, b, default, X, 0, out _)).IsFalse();
        await Assert.That(DirectionalReach.TryMeasureArc(default, Z, double.NaN, Math.Tau, a, b, default, X, 0, out _)).IsFalse();
        await Assert.That(DirectionalReach.TryMeasureArc(default, Z, 10, 0, a, b, default, X, 0, out _)).IsFalse();
        await Assert.That(DirectionalReach.TryMeasureArc(default, Z, 10, double.PositiveInfinity, a, b, default, X, 0, out _)).IsFalse();
        await Assert.That(DirectionalReach.TryMeasureArc(default, Z, 10, Math.Tau, a, b, default, X, double.NaN, out _)).IsFalse();
    }
}
