// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays step_back_halves_overshooting_steps and blend_returns_a_failed_knot_insertion.

namespace TedToolkit.Geometry.Tests;

internal sealed class FilletSpineBridgeTests
{
    [Test]
    public async Task Should_halve_overshoots_and_fair_the_cubic_between_the_trimmed_ends()
    {
        var previous = new LineSegment3d(default, new(1, 0, 0)).ToBSplineCurve();
        var next = new LineSegment3d(new(.5, -1, 0), new(.5, 1, 0)).ToBSplineCurve();
        await Assert.That(ExactRoundBuilder.TryCreateFilletSpineBridge(previous, next,
            (.5, new(1, 0, 0)), (.5, new(0, 2, 0)), 10, out var result, out var why)).IsTrue();
        await Assert.That(why).IsNull();
        await Assert.That(result!.Previous.DomainEnd).IsEqualTo(.25);
        await Assert.That(result.Next.DomainStart).IsEqualTo(.75);
        var bridge = result.Bridge;
        await Assert.That(bridge.Degree).IsEqualTo(3);
        await Assert.That(bridge.ControlPoints.Length).IsEqualTo(13);
        await Assert.That(bridge.Knots.ToArray().Where(t => t > 0 && t < 1)
            .SequenceEqual(Enumerable.Range(1, 9).Select(i => i / 10d))).IsTrue();
        var (a, tangentA) = bridge.EvaluateWithDerivative(0);
        var (b, tangentB) = bridge.EvaluateWithDerivative(1, SplineKnotSide.Left);
        await Assert.That(a).IsEqualTo(result.Previous.Evaluate(.25));
        await Assert.That(b).IsEqualTo(result.Next.Evaluate(.75));
        await AssertNear(tangentA, new(.75, 0, 0));
        await AssertNear(tangentB, new(0, .75, 0));
        await Assert.That(bridge.Evaluate(.5).OffsetFrom(new(.46875, .15625, 0)).Length).IsLessThan(1e-12);
        await Assert.That(previous.DomainEnd).IsEqualTo(1);
        await Assert.That(next.DomainStart).IsEqualTo(0);
    }

    [Test]
    public async Task Should_use_the_rail_speed_in_the_corresponding_centerline_chart()
    {
        var previous = new LineSegment3d(default, new(4, 0, 0)).ToBSplineCurve(new(2, 6));
        var next = new LineSegment3d(new(3, 0, 0), new(7, 2, 0)).ToBSplineCurve(new(10, 14));
        await Assert.That(ExactRoundBuilder.TryCreateFilletSpineBridge(previous, next,
            (5, new(4, 0, 0)), (11, new(0, 2, 0)), 1, out var result, out _)).IsTrue();
        await Assert.That(result!.Previous.DomainEnd).IsEqualTo(4.75);
        await Assert.That(result.Next.DomainStart).IsEqualTo(11.5);
        await Assert.That(result.Bridge.Evaluate(0).OffsetFrom(previous.Evaluate(4.75)).Length).IsLessThan(1e-12);
        await Assert.That(result.Bridge.Evaluate(1).OffsetFrom(next.Evaluate(11.5)).Length).IsLessThan(1e-12);
    }

    [Test]
    public async Task Should_preserve_the_native_knot_insertion_failure_and_the_first_zero_tangent_parameter()
    {
        var previous = new LineSegment3d(default, new(1, 0, 0)).ToBSplineCurve();
        var next = new LineSegment3d(new(2, 0, 0), new(3, 0, 0)).ToBSplineCurve();
        var tangent = new Vector3d(1, 0, 0);
        await Assert.That(ExactRoundBuilder.TryCreateFilletSpineBridge(previous, next,
            (1, tangent), (0, tangent), 0, out var result, out var why, [.5])).IsTrue();
        await Assert.That(result!.Bridge.Knots.ToArray().Count(t => t == .5)).IsEqualTo(1);
        await Assert.That(result.Bridge.Evaluate(.25).OffsetFrom(new(1.25, 0, 0)).Length).IsLessThan(1e-12);
        await Assert.That(ExactRoundBuilder.TryCreateFilletSpineBridge(previous, next,
            (1, tangent), (0, tangent), 0, out result, out why, [5])).IsFalse();
        await Assert.That(result).IsNull();
        await Assert.That(why is FilletSpineBridgeFailure.CurveConstructionFailed).IsTrue();
        foreach (var (first, second, failedAt) in new[]
        {
            (default(Vector3d), default(Vector3d), .3),
            (new Vector3d(1e-12, 0, 0), tangent, .3),
            (tangent, default(Vector3d), .7),
        })
        {
            await Assert.That(ExactRoundBuilder.TryCreateFilletSpineBridge(previous, next, (.3, first), (.7, second),
                1, out result, out why)).IsFalse();
            await Assert.That(result).IsNull();
            await Assert.That(why).IsEqualTo(new FilletSpineBridgeFailure.RailTangentZero(failedAt));
        }
    }

    private static async Task AssertNear(Vector3d actual, Vector3d expected) =>
        await Assert.That(actual.Subtract(expected).Length).IsLessThan(1e-12);
}
