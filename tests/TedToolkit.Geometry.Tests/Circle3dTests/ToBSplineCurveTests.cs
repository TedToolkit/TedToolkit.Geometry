// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts TestSmCreateCircle in tests/SM_API_test/src/TestSmCurves.cpp, USD BRep v1.0.2.

namespace TedToolkit.Geometry.Tests.Circle3dTests;

internal sealed class ToBSplineCurveTests
{
    [Test]
    public async Task Should_create_the_radius_ten_circle()
    {
        await Assert.That(BSplineCurve.TryCreateCircle(default, 10, out var created)).IsTrue();
        var curve = created!;

        await Assert.That(curve.Degree).IsEqualTo(2);
        await Assert.That(curve.ControlPoints.Length).IsEqualTo(9);
        await Assert.That(curve.DomainStart).IsEqualTo(0.0);
        await Assert.That(curve.DomainEnd).IsEqualTo(1.0);
        await Assert.That(curve.Evaluate(0)).IsEqualTo(new Point3d(10, 0, 0));
        await Assert.That(curve.Evaluate(1)).IsEqualTo(curve.Evaluate(0));
    }
}
