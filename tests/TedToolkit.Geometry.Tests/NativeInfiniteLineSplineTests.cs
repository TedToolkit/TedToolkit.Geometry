// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

namespace TedToolkit.Geometry.Tests;

internal sealed class NativeInfiniteLineSplineTests
{
    private const double NativeLimit = 1234567d;

    [Test]
    [Arguments(1d)]
    [Arguments(-1d)]
    public async Task Should_match_the_native_knots_controls_and_directed_clock(double sense)
    {
        // curve/line.rs::Line::infinite and make_nurb_owned, read by Curve::bspline_part.
        var line = new Line3d(new(4, -1, 9), new(3 * sense, 4 * sense, 0));
        var first = new Point3d(4 - 3 * NativeLimit * sense, -1 - 4 * NativeLimit * sense, 9);
        var last = new Point3d(4 + 3 * NativeLimit * sense, -1 + 4 * NativeLimit * sense, 9);
        var found = line.TryGetNativeSplineCarrier(out var spline);

        await Assert.That(found).IsTrue();
        var carrier = spline!;
        await Assert.That(carrier.Degree).IsEqualTo(1);
        await Assert.That(carrier.Weights.Length).IsEqualTo(0);
        await Assert.That(carrier.Knots.SequenceEqual([-NativeLimit, -NativeLimit, NativeLimit, NativeLimit])).IsTrue();
        await Assert.That(carrier.ControlPoints[0]).IsEqualTo(first);
        await Assert.That(carrier.ControlPoints[1]).IsEqualTo(last);
        foreach (var parameter in new[] { -NativeLimit, -37d, 0d, 42d, NativeLimit })
        {
            var (point, derivative) = carrier.EvaluateWithDerivative(parameter);
            await Assert.That(point.OffsetFrom(line.Evaluate(parameter)).Length).IsLessThan(2e-9);
            await Assert.That(derivative.Subtract(line.Direction).Length).IsLessThan(1e-12);
        }

        var beyond = 2 * NativeLimit;
        await Assert.That(line.Evaluate(beyond)).IsEqualTo(new Point3d(4 + 3 * beyond * sense, -1 + 4 * beyond * sense, 9));
        await Assert.That(() => carrier.Evaluate(beyond)).Throws<ArgumentOutOfRangeException>();
    }

    [Test]
    public async Task Should_refuse_invalid_or_unrepresentable_carriers()
    {
        await AssertRefused(default);
        await AssertRefused(new(new(0, 0, double.NaN), new(1, 0, 0)));
        await AssertRefused(new(default, new(0, double.PositiveInfinity, 0)));
        await AssertRefused(new(default, new(double.MaxValue, 0, 0)));
        await AssertRefused(new(default, new(1e302, 0, 0)));
        await AssertRefused(new(new(double.MaxValue, 0, 0), new(1, 0, 0)));
    }

    private static async Task AssertRefused(Line3d line)
    {
        var found = line.TryGetNativeSplineCarrier(out var carrier);
        await Assert.That(found).IsFalse();
        await Assert.That(carrier).IsNull();
    }
}
