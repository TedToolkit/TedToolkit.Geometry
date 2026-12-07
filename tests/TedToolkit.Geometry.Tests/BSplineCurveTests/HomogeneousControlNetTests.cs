// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// Adapts projection, approximation, control-net, and length cases in my_test_methods, USD BRep v1.0.2.

namespace TedToolkit.Geometry.Tests.BSplineCurveTests;

internal sealed class HomogeneousControlNetTests
{
    [Test]
    public async Task Should_round_trip_the_original_circle_and_polynomial_control_nets()
    {
        var projectionSource = new Circle3d(Frame3d.Identity, 1).ToBSplineCurve();
        var projected = projectionSource.TryProjectOntoPlane(PlaneProjection3d.Parallel(default, new(1, 0, 0)), out var flattened);
        await Assert.That(projected).IsTrue();
        await Assert.That(flattened!.Knots.SequenceEqual(projectionSource.Knots)).IsTrue();
        for (var i = 0; i <= 16; i++)
        {
            var parameter = i / 16d;
            var original = projectionSource.EvaluateWithDerivative(parameter);
            var image = flattened.EvaluateWithDerivative(parameter);
            await Assert.That(Distance(image.Point, original.Point with { X = 0 })).IsLessThanOrEqualTo(2e-15);
            await Assert.That(Math.Abs(image.Derivative.X)).IsLessThanOrEqualTo(1e-14);
            await Assert.That(Math.Abs(image.Derivative.Y - original.Derivative.Y)).IsLessThanOrEqualTo(2e-14);
        }
        var breaks = flattened.Knots.ToArray().Distinct().ToArray();
        var approximation = flattened.ApproximateAsSpline(1e-5, breaks);
        await Assert.That(approximation.MaximumSampledDeviation).IsLessThanOrEqualTo(1e-5);
        await Assert.That(approximation.Curve.DomainStart).IsEqualTo(breaks[0]);
        await Assert.That(approximation.Curve.DomainEnd).IsEqualTo(breaks[^1]);
        foreach (var parameter in breaks)
            await Assert.That(Distance(approximation.Curve.Evaluate(parameter), flattened.Evaluate(parameter))).IsLessThanOrEqualTo(2e-14);

        var frame = Frame3d.FromEulerAngles(0, 0, 0, new(1.5, 2.5, 0));
        var circle = new Circle3d(frame, 1).ToBSplineCurve();
        var cubic = BSplineCurve.CreateCubicFromControlPoints(
            [new(0, .1, 0), new(.2, 0, 0), new(.4, .2, -.1), new(.6, -.3, .2), new(1, 0, .1), new(1.1, .1, 0), new(1, .5, 0)]);
        await Assert.That(circle.Weights.Length).IsEqualTo(circle.ControlPoints.Length);
        await Assert.That(cubic.Weights.Length).IsEqualTo(0);

        var homogeneousCircle = circle.ToHomogeneousCurve();
        var knotSlice = homogeneousCircle.Knots[2..6].ToArray();
        await Assert.That(knotSlice.SequenceEqual(circle.Knots[2..6].ToArray())).IsTrue();
        for (var i = 0; i <= 4; i++)
        {
            var control = homogeneousCircle.ControlPoints[i];
            var finite = control.TryGetCartesianPoint(out var point);
            await Assert.That(finite).IsTrue();
            await Assert.That(Distance(point, circle.ControlPoints[i])).IsLessThanOrEqualTo(1e-15);
            await Assert.That(control.Weight).IsEqualTo(circle.Weights[i]);
            await Assert.That(control.Numerator.X).IsEqualTo(circle.ControlPoints[i].X * circle.Weights[i]);
            await Assert.That(control.Numerator.Y).IsEqualTo(circle.ControlPoints[i].Y * circle.Weights[i]);
            await Assert.That(control.Numerator.Z).IsEqualTo(0);
        }

        foreach (var source in new[] { circle, cubic })
        {
            var homogeneous = source.ToHomogeneousCurve();
            var rebuilt = new HomogeneousBSplineCurve(source.Degree, homogeneous.ControlPoints, homogeneous.Knots);
            var converted = rebuilt.TryToBSplineCurve(out var cartesian);
            await Assert.That(converted).IsTrue();
            await Assert.That(cartesian!.Knots.SequenceEqual(source.Knots)).IsTrue();
            for (var i = 0; i <= 16; i++)
            {
                var parameter = i / 16d;
                var expected = source.EvaluateWithDerivative(parameter);
                var actual = rebuilt.EvaluateWithDerivative(parameter);
                await Assert.That(Distance(actual.Point, expected.Point)).IsLessThanOrEqualTo(3e-15);
                await Assert.That(Distance(new(actual.Derivative.X, actual.Derivative.Y, actual.Derivative.Z),
                    new(expected.Derivative.X, expected.Derivative.Y, expected.Derivative.Z))).IsLessThanOrEqualTo(4e-14);
            }
        }

        var line = new LineSegment3d(new(1, 2, 0), new(3, 2, 0)).ToBSplineCurve();
        await Assert.That(Math.Abs(circle.GetArcLength() - Math.Tau)).IsLessThanOrEqualTo(1e-9);
        await Assert.That(Math.Abs(line.GetArcLength() - 2)).IsLessThanOrEqualTo(1e-12);
        await Assert.That(Math.Abs(homogeneousCircle.GetArcLength() - Math.Tau)).IsLessThanOrEqualTo(1e-9);
        await Assert.That(Math.Abs(line.ToHomogeneousCurve().GetArcLength() - 2)).IsLessThanOrEqualTo(1e-12);
    }

    private static double Distance(Point3d left, Point3d right) =>
        double.Hypot(double.Hypot(left.X - right.X, left.Y - right.Y), left.Z - right.Z);
}
