// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts TestSmCreateCurve in tests/SM_API_test/src/TestSmCurves.cpp, USD BRep v1.0.2.

namespace TedToolkit.Geometry.Tests.BSplineCurveTests;

internal sealed class CreateCubicFromControlPointsTests
{
    [Test]
    public async Task Should_use_the_supplied_controls_and_require_at_least_four()
    {
        Point3d[] controls = [new(0, 0, 0), new(10, -3, 0), new(20, 3, 0), new(30, -6, 0)];
        var curve = BSplineCurve.CreateCubicFromControlPoints(controls);

        await Assert.That(curve.Degree).IsEqualTo(3);
        await Assert.That(curve.ControlPoints.SequenceEqual(controls)).IsTrue();
        await Assert.That(curve.Knots.SequenceEqual([0, 0, 0, 0, 1, 1, 1, 1])).IsTrue();
        await Assert.That(curve.Weights.IsEmpty).IsTrue();
        for (var count = 0; count < controls.Length; count++)
        {
            var shortInput = controls[..count];
            Action create = () => BSplineCurve.CreateCubicFromControlPoints(shortInput);
            await Assert.That(create).Throws<ArgumentException>();
        }
    }
}
