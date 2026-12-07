// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Ports regressions for normals from SolidCore's eval/plan.rs.

namespace TedToolkit.Geometry.Tests;

internal sealed class SurfaceEvaluationPlanNormalTests
{
    private static readonly Bounds2d Unit = new(new Point2d(0, 0), new Point2d(1, 1));
    private static readonly Vector3d PositiveX = new(1, 0, 0);
    private static readonly Vector3d PositiveZ = new(0, 0, 1);

    [Test]
    [Arguments(1e-170)]
    [Arguments(1.0)]
    [Arguments(1e160)]
    public async Task Should_keep_the_normal_when_the_cross_product_would_underflow_or_overflow(double scale)
    {
        var plane = new PlanarSurface3d(default, new(0, scale, 0), new(0, 0, scale));
        var plan = SurfaceEvaluationPlan.Create(plane, Unit);
        var found = plan.TryEvaluateRegularNormal(new(.2, .4), out var point, out var normal);
        await Assert.That(found).IsTrue();
        await Assert.That(point).IsEqualTo(plane.Evaluate(.2, .4));
        await Assert.That(normal).IsEqualTo(PositiveX);
    }

    [Test]
    [Arguments(2, 1e-7)]
    [Arguments(2, 1.0)]
    [Arguments(2, 1e7)]
    [Arguments(6, 1e-7)]
    [Arguments(6, 1.0)]
    [Arguments(6, 1e7)]
    [Arguments(16, 1e-7)]
    [Arguments(16, 1.0)]
    [Arguments(16, 1e7)]
    public async Task Should_sample_inside_a_second_order_pole_at_either_end_and_in_either_axis(int degree, double scale)
    {
        foreach (var rational in new[] { false, true })
        foreach (var reverse in new[] { false, true })
        foreach (var swap in new[] { false, true })
        {
            var degreeU = swap ? 1 : degree;
            var degreeV = swap ? degree : 1;
            var controls = new HomogeneousPoint3d[(degreeU + 1) * (degreeV + 1)];
            for (var u = 0; u <= degreeU; u++)
            for (var v = 0; v <= degreeV; v++)
            {
                var (r, t) = swap ? (v, u) : (u, v);
                if (reverse)
                    r = degree - r;
                var x = (double)r / degree;
                var z = r * (r - 1d) / (degree * (degree - 1)) * t;
                var weight = rational ? 1 + .1 * (r % 3) : 1;
                controls[u * (degreeV + 1) + v] = HomogeneousPoint3d.FromCartesian(
                    new(scale * (7 + x), 2 * scale, scale * (5 + z)), weight);
            }
            var surface = new HomogeneousBSplineSurface(degreeU, degreeV, controls,
                BernsteinPolynomial.UnitKnots(degreeU + 1), BernsteinPolynomial.UnitKnots(degreeV + 1));
            var plan = SurfaceEvaluationPlan.Create(surface, Unit);
            var expected = new Vector3d(0, reverse != swap ? 1 : -1, 0);
            foreach (var t in new[] { 0d, .37, 1d })
            {
                var pole = reverse ? 1d : 0d;
                var uv = swap ? new Point2d(t, pole) : new Point2d(pole, t);
                await Assert.That(plan.TryEvaluateRegularNormal(uv, out _, out _)).IsFalse();
                var found = plan.TryEvaluateNormal(uv, out var point, out var normal);
                await Assert.That(found).IsTrue();
                await Assert.That(point).IsEqualTo(surface.Evaluate(uv.X, uv.Y));
                await Assert.That(normal.Subtract(expected).Length).IsLessThan(1e-8);
            }
        }
    }

    [Test]
    public async Task Should_recognize_unequal_weights_at_a_boundary_after_projecting_its_controls()
    {
        var boundary = new Point3d(7, 2, 5);
        var controls = new[]
        {
            HomogeneousPoint3d.FromCartesian(boundary, 1.1), HomogeneousPoint3d.FromCartesian(boundary, 1.6),
            HomogeneousPoint3d.FromCartesian(new(9, 2, 5), 1.2), HomogeneousPoint3d.FromCartesian(new(9, 2, 7), .9),
        };
        var surface = new HomogeneousBSplineSurface(1, 1, controls, [0, 0, 1, 1], [0, 0, 1, 1]);
        var plan = SurfaceEvaluationPlan.Create(surface, Unit);
        await Assert.That(plan.TryEvaluateRegularNormal(new(0, .37), out _, out _)).IsFalse();
        var found = plan.TryEvaluateNormal(new(0, .37), out var point, out var normal);
        await Assert.That(found).IsTrue();
        await Assert.That(point.OffsetFrom(boundary).Length).IsLessThan(1e-12);
        await Assert.That(normal.Subtract(new(0, -1, 0)).Length).IsLessThan(1e-8);
    }

    [Test]
    public async Task Should_keep_the_normal_of_a_translated_regular_boundary_with_short_parameter_spans()
    {
        var origin = Math.ScaleB(1, 47);
        var surface = new HomogeneousBSplineSurface(1, 1,
            [new(new(origin, origin, origin), 1), new(new(origin, origin, origin + 1), 1),
                new(new(origin, origin + 1, origin), 1), new(new(origin, origin + 1, origin + 1), 1)],
            [0, 0, 1e-6, 1e-6], [0, 0, 1e-6, 1e-6]);
        var plan = SurfaceEvaluationPlan.Create(surface, Unit);
        var found = plan.TryEvaluateRegularNormal(default, out var point, out var normal);
        await Assert.That(found).IsTrue();
        await Assert.That(point).IsEqualTo(new Point3d(origin, origin, origin));
        await Assert.That(normal.Subtract(PositiveX).Length).IsLessThan(1e-12);
    }

    [Test]
    public async Task Should_preserve_a_revolution_normal_under_mirror_placement_and_flip_for_swapped_parameters()
    {
        var segment = new LineSegment3d(new(2, 0, 0), new(2, 0, 5));
        var mirror = new Transform3d(default, new(-1, 0, 0), new(0, 1, 0), PositiveZ);
        var forward = SurfaceEvaluationPlan.Create(new PlacedRevolutionSurface3d(segment, default, PositiveZ, mirror, true), Unit);
        var swapped = SurfaceEvaluationPlan.Create(new PlacedRevolutionSurface3d(segment, default, PositiveZ, mirror), Unit);
        var foundForward = forward.TryEvaluateNormal(new(.5, 0), out var point, out var normal);
        var foundSwapped = swapped.TryEvaluateNormal(new(0, .5), out var swappedPoint, out var swappedNormal);
        await Assert.That(foundForward && foundSwapped).IsTrue();
        await Assert.That(point).IsEqualTo(new Point3d(-2, 0, 2.5));
        await Assert.That(swappedPoint).IsEqualTo(point);
        await Assert.That(normal).IsEqualTo(PositiveX);
        await Assert.That(swappedNormal).IsEqualTo(PositiveX.Scale(-1));
    }

    [Test]
    public async Task Should_report_failure_when_no_normal_can_be_sampled()
    {
        var skew = new PlanarSurface3d(default, PositiveX, new(1, 1e-12, 0));
        var plan = SurfaceEvaluationPlan.Create(skew, Unit);
        var found = plan.TryEvaluateNormal(new(.23, .71), out var point, out var normal);
        await Assert.That(found).IsFalse();
        await Assert.That(point).IsEqualTo(default(Point3d));
        await Assert.That(normal).IsEqualTo(default(Vector3d));
        await Assert.That(plan.TryEvaluateRegularNormal(new(double.NaN, 0), out _, out _)).IsFalse();
    }
}
