// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

namespace TedToolkit.Geometry.Tests;

internal sealed class AxisPointSpreadTests
{
    private static readonly Line3d ZAxis = new(new(1, 2, 0), new(0, 0, 2));

    [Test]
    public async Task Should_match_the_pinned_radial_angular_and_normal_samples()
    {
        // SolidCore tests/axial_common_axis.rs::points_about_an_axis_spread_in_closed_form (T49/#24786).
        var full = CreateCircleSamples(12, 3, 5, Math.Tau, 12);
        await AssertSpread(ZAxis, full, [], new(3, 3, Math.Tau / 12, 0));
        await AssertSpread(ZAxis, [.. full, new(1, 2, 7)], [], new(0, 3, Math.Tau / 12, 0));

        var half = CreateCircleSamples(7, 4, -1, Math.PI, 6);
        await AssertSpread(ZAxis, half, [], new(4, 4, Math.PI, 0));

        Point3d[] single = [new(4, 2, 0)];
        await AssertSpread(ZAxis, single, [new(0, 0, -5)], new(3, 3, Math.Tau, 1));
        await AssertSpread(ZAxis, single, [new(1, 1, 0)], new(3, 3, Math.Tau, 0));
        await AssertSpread(ZAxis, single, [new(Math.Sqrt(3), 0, 1)], new(3, 3, Math.Tau, .5));
    }

    [Test]
    [Arguments(1d)]
    [Arguments(-1d)]
    [Arguments(1e-12)]
    [Arguments(-4e307)]
    public async Task Should_measure_the_same_samples_with_signed_and_scaled_axis_directions(double scale)
    {
        var axis = new Line3d(new(7, -2, 1), new(0, 3 * scale, 4 * scale));
        Point3d[] points = [Sample(-170, 2, 4), Sample(20, 5, -2), Sample(-20, 3, 1)];
        Vector3d[] normals = [new(Math.Sqrt(3), .6, .8), default, new(0, 6e-14, 8e-14), new(2, 0, 0)];
        await AssertSpread(axis, points, normals, new(2, 5, double.DegreesToRadians(170), .5));

        static Point3d Sample(double degrees, double radius, double level)
        {
            var (sin, cos) = Math.SinCos(double.DegreesToRadians(degrees));
            return new(7 + radius * cos, -2 + .8 * radius * sin + .6 * level, 1 - .6 * radius * sin + .8 * level);
        }
    }

    [Test]
    public async Task Should_count_near_axis_points_for_radii_before_admitting_their_angles()
    {
        var axis = new Line3d(default, new(0, 0, 1));
        Point3d[] radial = [new(2, 0, 0), new(0, 2, 0)];
        await AssertSpread(axis, [.. radial, new(-.5, 0, 1e12)], [], new(.5, 2, 1.5 * Math.PI, 0));
        await AssertSpread(axis, [.. radial, new(-2, 0, 1e12)], [], new(2, 2, Math.PI, 0));
        await AssertSpread(axis, [new(0, 0, 3), new(0, 0, -4)], [], new(0, 0, Math.Tau, 0));

        var found = AxisPointQueries.TryGetSpreadAboutAxis(axis, [new(1e-200, 0, 1e200)], [], out var spread);
        await Assert.That(found).IsTrue();
        await Assert.That(spread.MinimumRadius / 1e-200).IsEqualTo(1).Within(1e-12);
        await Assert.That(spread.MaximumRadius).IsEqualTo(spread.MinimumRadius);
        await Assert.That(spread.MaximumAngularGap).IsEqualTo(Math.Tau);

        var axialScale = Math.ScaleB(1, 100);
        await AssertSpread(new(default, new(0, 3, 4)), [new(0, 3 * axialScale, 4 * axialScale)], [],
            new(0, 0, Math.Tau, 0));
    }

    [Test]
    public async Task Should_refuse_invalid_inputs_without_leaving_a_partial_spread()
    {
        Point3d[] points = [new(1, 0, 0)];
        await AssertRejected(ZAxis, [], []);
        await AssertRejected(default, points, []);
        await AssertRejected(new(default, new(0, 0, 1e-300)), points, []);
        await AssertRejected(new(new(double.NaN, 0, 0), new(0, 0, 1)), points, []);
        await AssertRejected(new(default, new(0, 0, double.PositiveInfinity)), points, []);
        await AssertRejected(ZAxis, [.. points, new(double.NaN, 0, 1)], []);
        await AssertRejected(ZAxis, points, [new(0, 0, 1), new(0, double.PositiveInfinity, 0)]);
        await AssertRejected(new(new(-double.MaxValue, 0, 0), new(0, 0, 1)), [new(double.MaxValue, 0, 0)], []);
    }

    private static Point3d[] CreateCircleSamples(int count, double radius, double height, double turn, int divisions)
    {
        var result = new Point3d[count];
        for (var i = 0; i < count; i++)
        {
            var (sin, cos) = Math.SinCos(turn * i / divisions);
            result[i] = new(1 + radius * cos, 2 + radius * sin, height);
        }

        return result;
    }

    private static async Task AssertSpread(Line3d axis, Point3d[] points, Vector3d[] normals, AxisPointSpread expected)
    {
        var found = AxisPointQueries.TryGetSpreadAboutAxis(axis, points, normals, out var actual);
        await Assert.That(found).IsTrue();
        await Assert.That(actual.MinimumRadius).IsEqualTo(expected.MinimumRadius).Within(1e-12);
        await Assert.That(actual.MaximumRadius).IsEqualTo(expected.MaximumRadius).Within(1e-12);
        await Assert.That(actual.MaximumAngularGap).IsEqualTo(expected.MaximumAngularGap).Within(1e-12);
        await Assert.That(actual.MaximumNormalLean).IsEqualTo(expected.MaximumNormalLean).Within(1e-12);
    }

    private static async Task AssertRejected(Line3d axis, Point3d[] points, Vector3d[] normals)
    {
        var found = AxisPointQueries.TryGetSpreadAboutAxis(axis, points, normals, out var actual);
        await Assert.That(found).IsFalse();
        await Assert.That(actual).IsEqualTo(default(AxisPointSpread));
    }
}
