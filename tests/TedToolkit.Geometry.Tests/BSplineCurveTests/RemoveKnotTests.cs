// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Mirrors TestSmRemoveOneKnotLargeRange in tests/SM_API_test/src/TestSmCurves.cpp, USD BRep v1.0.2.

namespace TedToolkit.Geometry.Tests.BSplineCurveTests;

internal sealed class RemoveKnotTests
{
    /// <summary>Removes a just-inserted knot on a two-million-unit domain and preserves all eleven sampled positions.</summary>
    [Test]
    public async Task Should_preserve_shape_when_removing_an_inserted_knot_over_a_long_domain()
    {
        var original = new BSplineCurve(3, [new(0, 0, 0), new(1, 2, 0), new(3, 2, 0), new(4, 0, 0)],
            [0, 0, 0, 0, 2e6, 2e6, 2e6, 2e6]);
        var before = new Point3d[11];
        for (var i = 0; i < before.Length; i++)
            before[i] = original.Evaluate(2e5 * i);

        var inserted = original.InsertKnot(1e6);
        var (restored, removedCount) = inserted.RemoveKnot(1e6, 1e-6);
        var (homogeneous, homogeneousCount) = original.ToHomogeneousCurve().InsertKnot(1e6).RemoveKnot(1e6, 1e-6);
        await Assert.That(removedCount).IsEqualTo(1);
        await Assert.That(homogeneousCount).IsEqualTo(removedCount);
        for (var i = 0; i < before.Length; i++)
        {
            var parameter = 2e5 * i;
            var point = restored.Evaluate(parameter);
            var distance = double.Hypot(double.Hypot(point.X - before[i].X, point.Y - before[i].Y), point.Z - before[i].Z);
            await Assert.That(distance).IsLessThanOrEqualTo(1e-12).Because($"u={parameter:R}");
            var position = homogeneous.Evaluate(parameter);
            var projectiveDistance = double.Hypot(double.Hypot(position.X - before[i].X, position.Y - before[i].Y), position.Z - before[i].Z);
            await Assert.That(projectiveDistance).IsLessThanOrEqualTo(1e-12).Because($"u={parameter:R}");
        }
    }
}
