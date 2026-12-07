// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Mirrors TestSmNLibExtendAtFullMultiplicityKnot in tests/SM_API_test/src/TestSmCurves.cpp, USD BRep v1.0.2.

namespace TedToolkit.Geometry.Tests.BSplineCurveTests;

internal sealed class ExtensionTests
{
    /// <summary>Extends both ends in both modes without adding knots at the internal break or changing the original samples.</summary>
    [Test]
    public async Task Should_preserve_the_original_shape_when_extending_at_a_full_interior_knot()
    {
        var curve = BSplineCurve.FromControlNet(2,
            [new(0, 0, 0), new(1, 1, 0), new(2, 0, 0), new(3, 0, 0), new(4, 1, 0), new(5, 0, 0)],
            [0, 0, 0, 0.5, 0.5, 0.5, 1, 1, 1], [1, 1, 1, 1, 1, 1]);

        BSplineCurve[] extensions =
        [
            curve.ExtendToParameter(-0.2),
            curve.ExtendToParameter(1.2),
            curve.ExtendByDistance(0.5, CurveEnd.Start),
            curve.ExtendByDistance(0.5, CurveEnd.End),
        ];
        foreach (var extended in extensions)
        {
            await Assert.That(extended.ControlPoints.Length).IsEqualTo(6);
            await Assert.That(extended.Knots.Length).IsEqualTo(9);
            await Assert.That(extended.Knots[3]).IsEqualTo(0.5);
            await Assert.That(extended.Knots[5]).IsEqualTo(0.5);
            for (var i = 0; i <= 10; i++)
            {
                var parameter = 0.1 * i;
                var before = curve.Evaluate(parameter);
                var after = extended.Evaluate(parameter);
                var error = Math.Abs(after.X - before.X) + Math.Abs(after.Y - before.Y);
                await Assert.That(error).IsLessThanOrEqualTo(1e-9).Because($"u={parameter:R}");
            }
        }
    }
}
