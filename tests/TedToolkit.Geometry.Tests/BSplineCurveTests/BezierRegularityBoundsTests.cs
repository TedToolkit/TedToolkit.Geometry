// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the #11574 conic and scaled-weight span bounds in nurbs/b_spline_curve/p3.rs.

namespace TedToolkit.Geometry.Tests;

internal sealed class BezierRegularityBoundsTests
{
    [Test]
    public async Task Should_bound_the_speed_and_radius_of_the_native_rational_quarter_circle()
    {
        var quarter = new BSplineCurve(2, [new(2, 0, 0), new(2, 2, 0), new(0, 2, 0)],
            [0, 0, 0, 1, 1, 1], [1, Math.Sqrt(.5), 1]);
        var bounds = quarter.ReadBezierRegularityBounds(CancellationToken.None)!.Value;
        await Assert.That(bounds.Speed).IsEqualTo(2d).Within(1e-12);
        await Assert.That(bounds.Radius).IsEqualTo(.25).Within(1e-12);
        await Assert.That(bounds.Speed).IsLessThanOrEqualTo(2 * Math.Sqrt(2));
        await Assert.That(bounds.Radius).IsLessThanOrEqualTo(2);
        await Assert.That(quarter.FindFirstLowSpeed()).IsNull();
        await Assert.That(quarter.FindSmallCurvatureRadius()).IsNull();
        await Assert.That(quarter.FindMinimumCurvatureRadius()!.Value.Radius).IsEqualTo(2d).Within(1e-12);
    }

    [Test]
    public async Task Should_use_each_span_width_in_the_native_polyline_bounds()
    {
        var polyline = new BSplineCurve(1, [default, new(2, 0, 0), new(2, 3, 0), new(5, 7, 0)],
            [0, 0, 1, 1.5, 4, 4]);
        var bounds = polyline.ReadBezierRegularityBounds(CancellationToken.None)!.Value;
        await Assert.That(bounds.Speed).IsEqualTo(2d).Within(1e-12);
        await Assert.That(bounds.Radius).IsEqualTo(double.PositiveInfinity);
        await Assert.That(polyline.FindFirstLowSpeed()).IsNull();
        await Assert.That(polyline.FindSmallCurvatureRadius()).IsNull();
    }

    [Test]
    public async Task Should_normalize_weights_before_bounding_the_quadratic_hodograph()
    {
        Point3d[] points = [new(-.0005, .25, 0), new(0, -.25, 0), new(.0005, .25, 0)];
        double[] knots = [0, 0, 0, 1, 1, 1];
        var curve = new BSplineCurve(2, points, knots, [1, .9, 1]);
        var scaled = new BSplineCurve(2, points, knots, [1e-200, .9e-200, 1e-200]);
        var ordinary = curve.ReadBezierRegularityBounds(CancellationToken.None)!.Value;
        var tiny = scaled.ReadBezierRegularityBounds(CancellationToken.None)!.Value;
        await Assert.That(tiny.Speed).IsGreaterThan(0);
        await Assert.That(tiny.Radius).IsGreaterThan(0);
        await Assert.That(tiny.Speed).IsEqualTo(ordinary.Speed).Within(1e-12 * ordinary.Speed);
        await Assert.That(tiny.Radius).IsEqualTo(ordinary.Radius).Within(1e-12 * ordinary.Radius);
    }

    [Test]
    public async Task Should_still_find_the_existing_hairpins_small_radius_when_only_its_speed_clears()
    {
        var hairpin = FindSmallCurvatureRadiusTests.Curve(0);
        var bounds = hairpin.ReadBezierRegularityBounds(CancellationToken.None)!.Value;
        var issue = hairpin.FindSmallCurvatureRadius();
        await Assert.That(issue.HasValue).IsTrue();
        await Assert.That(bounds.Speed).IsGreaterThan(issue!.Value.Tolerance);
        await Assert.That(bounds.Radius).IsLessThan(issue.Value.Tolerance);
        await Assert.That(issue.Value.Minimum.Parameter).IsEqualTo(.5).Within(1e-7);
        await Assert.That(issue.Value.Minimum.Radius).IsEqualTo(.0000125).Within(1e-9);
    }
}
