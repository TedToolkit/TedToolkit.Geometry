// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class PreparedUvFluxCurveTests
{
    [Test]
    public async Task Should_reuse_the_converted_curve_for_the_native_flux_partition_and_every_sample()
    {
        var w = Math.Sqrt(.5);
        UvCurveRecord[] records =
        [
            new SplineCurve2dRecord(1, [default, new(1, 0)], [0, 1, 2, 3]),
            new HomogeneousSplineCurve2dRecord(2,
                [new(new(1, 0), 1), new(new(w, w), w), new(new(0, 1), 1)], [0, 0, 0, 1, 1, 1]),
            new SplineCurve2dRecord(2,
                [new(0, 0), new(1, 1), new(2, 0), new(3, 1)], [-2, -1, 0, 1, 2, 3, 4]),
        ];
        foreach (var record in records)
        {
            var prepared = UvCurveOperations.PrepareFluxCurve(record);
            var curve = UvCurveConverter.ToKernel(record);
            var intervals = UvCurveOperations.GetFluxIntervals(record);
            await Assert.That(prepared.GetIntervals().AsSpan().SequenceEqual(intervals)).IsTrue();
            foreach (var interval in intervals)
            for (var sample = 0; sample <= 8; sample++)
            {
                var parameter = interval.Evaluate(sample / 8d);
                var direct = curve.EvaluateWithDerivative(parameter);
                await Assert.That(prepared.TryEvaluateFirst(parameter, out var p, out var d)).IsTrue();
                await Assert.That((p, d)).IsEqualTo(direct);
            }
            await Assert.That(prepared.TryEvaluateFirst(double.NaN, out _, out _)).IsFalse();
            await Assert.That(prepared.TryEvaluateFirst(curve.DomainStart - 1e-9, out _, out _)).IsFalse();
            await Assert.That(prepared.TryEvaluateFirst(curve.DomainEnd + 1e-9, out _, out _)).IsFalse();
            await Assert.That(prepared.GetIntervals().AsSpan().SequenceEqual(intervals)).IsTrue();
        }
    }

    [Test]
    public async Task Should_read_unclamped_local_basis_values_within_native_endpoint_rounding()
    {
        var unclamped = UvCurveOperations.PrepareFluxCurve(new SplineCurve2dRecord(1,
            [default, new(1, 0)], [0, 1, 2, 3]));
        await Assert.That(unclamped.TryEvaluateFirst(Math.BitDecrement(1d), out var before, out var beforeSlope)).IsTrue();
        await Assert.That(before).IsEqualTo(default(Point2d));
        await Assert.That(beforeSlope).IsEqualTo(default(Vector2d));
        await Assert.That(unclamped.TryEvaluateFirst(Math.BitIncrement(2d), out var after, out var afterSlope)).IsTrue();
        await Assert.That(after).IsEqualTo(new Point2d(1, 0));
        await Assert.That(afterSlope).IsEqualTo(default(Vector2d));

        var clamped = UvCurveOperations.PrepareFluxCurve(new SplineCurve2dRecord(1,
            [default, new(1, 0)], [0, 0, 1, 1]));
        await Assert.That(clamped.TryEvaluateFirst(Math.BitDecrement(0d), out _, out _)).IsFalse();
        await Assert.That(clamped.TryEvaluateFirst(Math.BitIncrement(1d), out _, out _)).IsFalse();
    }
}
