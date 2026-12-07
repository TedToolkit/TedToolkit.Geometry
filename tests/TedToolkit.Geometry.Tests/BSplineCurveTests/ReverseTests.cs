// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Mirrors TestSmReverseUnclampedCurve in tests/SM_API_test/src/TestSmCurves.cpp, USD BRep v1.0.2.

namespace TedToolkit.Geometry.Tests.BSplineCurveTests;

internal sealed class ReverseTests
{
    /// <summary>Checks the reversed active domain and all eleven original samples of the unclamped rational curve.</summary>
    [Test]
    public async Task Should_trace_an_unclamped_curve_backwards()
    {
        var curve = BSplineCurve.CreateUnclamped(2, [new(0, 0, 0), new(1, 1, 0), new(2, 0, 0), new(3, 1, 0)],
            [0, 0, 0, 1.2, 2, 3, 4], [1, 1.25, 1.5, 1.75]);
        var before = new Point3d[11];
        for (var i = 0; i < before.Length; i++)
            before[i] = curve.Evaluate(0.05 + 0.19 * i);

        var (reversed, interval) = curve.Reverse(new ParameterInterval(curve.DomainStart, curve.DomainEnd));
        var (homogeneous, homogeneousInterval) = curve.ToHomogeneousCurve().Reverse(new ParameterInterval(curve.DomainStart, curve.DomainEnd));
        await Assert.That(interval).IsEqualTo(new ParameterInterval(2, 4));
        await Assert.That(homogeneousInterval).IsEqualTo(interval);
        await Assert.That(homogeneous.Knots.SequenceEqual(reversed.Knots)).IsTrue();
        await Assert.That(reversed.DomainStart).IsEqualTo(2d);
        await Assert.That(reversed.DomainEnd).IsEqualTo(4d);

        for (var i = 0; i < before.Length; i++)
        {
            var parameter = 4 - (0.05 + 0.19 * i);
            var after = reversed.Evaluate(parameter);
            var difference = Math.Abs(after.X - before[i].X) + Math.Abs(after.Y - before[i].Y) + Math.Abs(after.Z - before[i].Z);
            await Assert.That(difference).IsLessThanOrEqualTo(1e-12).Because($"u={parameter:R}");
            var weighted = homogeneous.Evaluate(parameter);
            var weightedDifference = Math.Abs(weighted.X - before[i].X) + Math.Abs(weighted.Y - before[i].Y) + Math.Abs(weighted.Z - before[i].Z);
            await Assert.That(weightedDifference).IsLessThanOrEqualTo(1e-12).Because($"u={parameter:R}");
        }
    }
}
