// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

namespace TedToolkit.Geometry.Tests;

internal sealed class SplineElevationUlpTests
{
    [Test]
    [Arguments(false, 1)]
    [Arguments(false, 2)]
    [Arguments(false, 3)]
    [Arguments(true, 1)]
    [Arguments(true, 2)]
    [Arguments(true, 3)]
    public async Task Should_preserve_a_degree_elevated_curve_when_two_knots_are_ulps_apart(bool rational, int increment)
    {
        // nurbs/crv_tool/p1.rs::elevation_keeps_the_curve_when_knots_are_ulps_apart.
        Point3d[] points = [new(0, 0, 0), new(1, 2, 0), new(2, -1, 1), new(3, 2, 0),
            new(4, 0, 2), new(5, 1, 0), new(6, 0, 0)];
        var knots = CloseKnots();
        double[] weights = rational ? [1, 1, 2, .5, 1, 3, 1] : [];
        var source = new BSplineCurve(3, points, knots, weights);
        var elevated = source.ElevateDegree(3 + increment);

        await Assert.That(elevated.Degree).IsEqualTo(3 + increment);
        await Assert.That(elevated.ControlPoints[0]).IsEqualTo(points[0]);
        await Assert.That(elevated.ControlPoints[^1]).IsEqualTo(points[^1]);
        await Assert.That(elevated.Knots.SequenceEqual(ElevatedKnots(knots, increment))).IsTrue();
        if (rational)
        {
            await Assert.That(elevated.Weights[0]).IsEqualTo(weights[0]);
            await Assert.That(elevated.Weights[^1]).IsEqualTo(weights[^1]);
        }

        var error = 0d;
        foreach (var parameter in Enumerable.Range(1, 399).Select(i => i / 400d)
                     .Append(Math.BitIncrement(.5)).Append(knots[6]))
        foreach (var side in new[] { SplineKnotSide.Left, SplineKnotSide.Right })
        {
            var difference = source.Evaluate(parameter, side).OffsetFrom(elevated.Evaluate(parameter, side));
            error = Math.Max(error, difference.Length);
        }
        await Assert.That(error).IsLessThan(1e-12);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_copy_the_control_at_a_full_multiplicity_knot(bool rational)
    {
        // nurbs/crv_tool/p1.rs::elevation_copies_the_points_at_full_multiplicity_knots.
        var points = Enumerable.Range(0, 7).Select(i => new Point3d(.1 * i * i, Math.Sin(i), 0)).ToArray();
        double[] knots = [0, 0, 0, 0, .4, .4, .4, 1, 1, 1, 1];
        double[] weights = rational ? [1, 1, 2, .7, 1, 3, 1] : [];
        var source = new BSplineCurve(3, points, knots, weights);
        var elevated = source.ElevateDegree(5);
        await Assert.That(elevated.Knots.SequenceEqual(ElevatedKnots(knots, 2))).IsTrue();
        await Assert.That(elevated.ControlPoints[5]).IsEqualTo(points[3]);
        if (rational)
            await Assert.That(elevated.Weights[5]).IsEqualTo(weights[3]);
    }

    [Test]
    [Arguments(true, 1)]
    [Arguments(true, 2)]
    [Arguments(true, 3)]
    [Arguments(false, 1)]
    [Arguments(false, 2)]
    [Arguments(false, 3)]
    public async Task Should_preserve_a_degree_elevated_surface_when_two_knots_are_ulps_apart(bool alongU, int increment)
    {
        // nurbs/srf_tool/p2.rs::elevate_keeps_the_surface_when_knots_are_ulps_apart.
        var points = new Point3d[49];
        for (var i = 0; i < 7; i++)
        for (var j = 0; j < 7; j++)
            points[i * 7 + j] = new(i, j, Math.Sin(1.3 * i - .7 * j));
        var knots = CloseKnots();
        var source = new BSplineSurface(3, 3, points, knots, knots);
        var elevated = alongU ? source.ElevateDegreeU(3 + increment) : source.ElevateDegreeV(3 + increment);

        await Assert.That(elevated.DegreeU).IsEqualTo(alongU ? 3 + increment : 3);
        await Assert.That(elevated.DegreeV).IsEqualTo(alongU ? 3 : 3 + increment);
        await Assert.That(elevated.KnotsU.SequenceEqual(alongU ? ElevatedKnots(knots, increment) : knots)).IsTrue();
        await Assert.That(elevated.KnotsV.SequenceEqual(alongU ? knots : ElevatedKnots(knots, increment))).IsTrue();
        var error = 0d;
        for (var i = 0; i <= 10; i++)
        for (var j = 0; j <= 10; j++)
            error = Math.Max(error, source.Evaluate(i / 10d, j / 10d).OffsetFrom(elevated.Evaluate(i / 10d, j / 10d)).Length);
        await Assert.That(error).IsLessThan(1e-12);
    }

    [Test]
    public async Task Should_preserve_the_four_coordinate_curve_with_signed_and_zero_weights()
    {
        // Exercise the same elevation plan without projecting the homogeneous controls.
        var points = new HomogeneousPoint3d[] { new(new(0, 0, 0), 1), new(new(1, 2, 0), 1), new(new(4, -2, 2), 2),
            new(new(3, 2, 0), 0), new(new(4, 0, 2), -1), new(new(5, 1, 0), 3), new(new(6, 0, 0), 1) };
        var source = new HomogeneousBSplineCurve(3, points, CloseKnots());
        var elevated = source.ElevateDegree(5);
        var error = 0d;
        for (var i = 0; i <= 400; i++)
        {
            var original = source.EvaluateHomogeneous(i / 400d);
            var result = elevated.EvaluateHomogeneous(i / 400d);
            error = Math.Max(error, original.Numerator.Subtract(result.Numerator).Length);
            error = Math.Max(error, Math.Abs(original.Weight - result.Weight));
        }
        await Assert.That(error).IsLessThan(1e-12);
    }

    private static double[] CloseKnots() => [0, 0, 0, 0, .3, .5, Math.BitIncrement(Math.BitIncrement(Math.BitIncrement(.5))), 1, 1, 1, 1];

    private static double[] ElevatedKnots(double[] knots, int increment) =>
        knots.GroupBy(knot => knot).SelectMany(run => Enumerable.Repeat(run.Key, run.Count() + increment)).ToArray();
}
