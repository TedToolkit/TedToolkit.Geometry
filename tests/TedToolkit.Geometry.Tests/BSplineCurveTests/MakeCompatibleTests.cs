// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts TestSmMakeCurvesCompatible in tests/SM_API_test/src/TestSmCurves.cpp, USD BRep v1.0.2.

namespace TedToolkit.Geometry.Tests.BSplineCurveTests;

internal sealed class MakeCompatibleTests
{
    [Test]
    public async Task Should_match_the_spline_bases_of_two_circles()
    {
        var first = new Circle3d(default, 5).ToBSplineCurve();
        Frame3d.TryCreateFromStep(new(0, 0, 5), new(0, 0, 1), new(1, 0, 0), out var frame);
        var second = new Circle3d(frame, 3).ToBSplineCurve();

        var result = BSplineCurve.MakeCompatible([first, second]);

        await Assert.That(result.Length).IsEqualTo(2);
        await Assert.That(result[0].Degree).IsEqualTo(result[1].Degree);
        await Assert.That(result[0].Knots.SequenceEqual(result[1].Knots)).IsTrue();
        await Assert.That(result[0].Evaluate(0)).IsEqualTo(new Point3d(5, 0, 0));
        await Assert.That(result[1].Evaluate(0)).IsEqualTo(new Point3d(3, 0, 5));
    }
}
