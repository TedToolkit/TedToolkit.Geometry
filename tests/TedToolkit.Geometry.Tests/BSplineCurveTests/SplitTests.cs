// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Mirrors TestSmNLibSplitAtFullMultiplicityKnot in tests/SM_API_test/src/TestSmCurves.cpp, USD BRep v1.0.2.

namespace TedToolkit.Geometry.Tests.BSplineCurveTests;

internal sealed class SplitTests
{
    /// <summary>Separates existing Bézier pieces at a full knot and rejects empty pieces at unclamped endpoints.</summary>
    [Test]
    public async Task Should_separate_a_full_knot_and_reject_active_endpoint_splits()
    {
        Point3d[] points = [new(0, 0, 0), new(1, 1, 0), new(2, 0, 0), new(3, 0, 0), new(4, 1, 0), new(5, 0, 0)];
        double[] weights = [1, 1, 1, 1, 1, 1];
        var broken = BSplineCurve.FromControlNet(2, points, [0, 0, 0, 0.5, 0.5, 0.5, 1, 1, 1], weights);
        var (left, right) = broken.Split(0.5);
        await Assert.That(left.ControlPoints.Length).IsEqualTo(3);
        await Assert.That(right.ControlPoints.Length).IsEqualTo(3);
        await Assert.That(left.Knots.Length).IsEqualTo(6);
        await Assert.That(right.Knots.Length).IsEqualTo(6);
        await Assert.That(left.ControlPoints.SequenceEqual(points.AsSpan(0, 3))).IsTrue();
        await Assert.That(right.ControlPoints.SequenceEqual(points.AsSpan(3))).IsTrue();
        await Assert.That(left.Knots.ToArray().SequenceEqual([0, 0, 0, 0.5, 0.5, 0.5])).IsTrue();
        await Assert.That(right.Knots.ToArray().SequenceEqual([0.5, 0.5, 0.5, 1, 1, 1])).IsTrue();
        var homogeneous = broken.ToHomogeneousCurve();
        var (weightedLeft, weightedRight) = homogeneous.Split(.5);
        await Assert.That(weightedLeft.Knots.SequenceEqual(left.Knots)).IsTrue();
        await Assert.That(weightedRight.Knots.SequenceEqual(right.Knots)).IsTrue();
        await Assert.That(weightedLeft.ControlPoints.SequenceEqual(homogeneous.ControlPoints[..3])).IsTrue();
        await Assert.That(weightedRight.ControlPoints.SequenceEqual(homogeneous.ControlPoints[3..])).IsTrue();

        var startsInside = BSplineCurve.FromControlNet(2, points.AsSpan(0, 5), [-2, 0, 0, 0, 0.5, 1, 2, 3], weights.AsSpan(0, 5));
        var endsInside = BSplineCurve.FromControlNet(2, points.AsSpan(0, 4), [-2, -1, 0, 0.8, 2, 3, 4], weights.AsSpan(0, 4));
        Action splitStart = () => startsInside.Split(0);
        Action splitEnd = () => endsInside.Split(2);
        await Assert.That(splitStart).Throws<ArgumentOutOfRangeException>();
        await Assert.That(splitEnd).Throws<ArgumentOutOfRangeException>();
        Action splitWeightedStart = () => startsInside.ToHomogeneousCurve().Split(0);
        Action splitWeightedEnd = () => endsInside.ToHomogeneousCurve().Split(2);
        await Assert.That(splitWeightedStart).Throws<ArgumentOutOfRangeException>();
        await Assert.That(splitWeightedEnd).Throws<ArgumentOutOfRangeException>();
    }
}
