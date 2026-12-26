// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Exercises the native EvalError variants through spline evaluation and collapse_near.

namespace TedToolkit.Geometry.Tests;

internal sealed class SurfaceEvaluationFailureTests
{
    private static ReadOnlySpan<double> LinearKnots => [0, 0, 1, 1];
    private static Bounds2d Unit => new(0, 0, 1, 1);

    [Test]
    public async Task Should_apply_the_native_degree_and_knot_count_limits_when_creating_an_evaluator()
    {
        foreach (var (degree, expected) in new[] { (16, true), (17, false) })
        {
            var knots = Enumerable.Repeat(0d, degree + 1).Concat(Enumerable.Repeat(1d, degree + 1)).ToArray();
            var accepted = SurfaceEvaluationPlan.TryCreate(Grid(degree, degree + 1, knots), Unit, out var plan, out var reason);
            await Assert.That(accepted).IsEqualTo(expected);
            if (accepted)
                await Assert.That(reason).IsNull();
            else
            {
                await Assert.That(plan).IsNull();
                await Assert.That(reason!.Kind).IsEqualTo(EvaluationFailureKind.Unsupported);
                await Assert.That(reason.ToString()).IsEqualTo("not supported yet: a spline surface of degree (17, 1)");
            }
        }
        const int maximumKnots = 1 << 18;
        foreach (var count in new[] { 4095, maximumKnots - 2, maximumKnots - 1 })
        {
            var knots = new double[count + 2];
            for (var i = 1; i <= count; i++)
                knots[i] = i - 1;
            knots[^1] = count - 1;
            var accepted = SurfaceEvaluationPlan.TryCreate(Grid(1, count, knots), Unit, out _, out var reason);
            await Assert.That(accepted).IsEqualTo(knots.Length <= maximumKnots);
            if (accepted)
                await Assert.That(reason).IsNull();
            else
            {
                await Assert.That(reason!.Kind).IsEqualTo(EvaluationFailureKind.TooLarge);
                await Assert.That(reason.ToString()).IsEqualTo("too large: a spline surface of 262143 × 2 points");
            }
        }

        static BSplineSurface Grid(int degree, int count, double[] knots)
        {
            var points = new Point3d[2 * count];
            for (var u = 0; u < count; u++)
            {
                points[2 * u] = new(u, 0, 0);
                points[2 * u + 1] = new(u, 1, 0);
            }
            return new(degree, 1, points, knots, LinearKnots);
        }
    }

    [Test]
    public async Task Should_check_revolution_profile_degree_before_the_native_axis_normalization()
    {
        foreach (int degree in new[] { 16, 17 })
        {
            var knots = Enumerable.Repeat(0d, degree + 1).Concat(Enumerable.Repeat(1d, degree + 1)).ToArray();
            var points = Enumerable.Range(0, degree + 1).Select(i => new Point3d(1, 0, i)).ToArray();
            ICurve3d[] profiles = [new BSplineCurve(degree, points, knots),
                new HomogeneousBSplineCurve(degree, points.Select(p => new HomogeneousPoint3d(new(p.X, p.Y, p.Z), 1)).ToArray(), knots)];
            foreach (var profile in profiles)
                foreach (double axis in new[] { 1e-10, 1e-9, 2e-9, double.MaxValue })
                {
                    var surface = new PlacedRevolutionSurface3d(profile, default, new(0, 0, axis), Transform3d.Identity, true);
                    bool valid = SurfaceEvaluationPlan.TryCreate(surface, Unit, out var plan, out var failure);
                    await Assert.That(valid).IsEqualTo(degree == 16 && axis == 2e-9);
                    if (valid)
                        await Assert.That(failure).IsNull();
                    else
                    {
                        await Assert.That(plan).IsNull();
                        await Assert.That(failure!.ToString()).IsEqualTo(degree == 17 ?
                            "not supported yet: a spline curve of degree 17" : "invalid geometry: revolution axis");
                    }
                }
        }
    }

    [Test]
    public async Task Should_distinguish_a_missing_value_from_a_pole_with_no_limiting_normal()
    {
        var line = SurfaceEvaluationPlan.Create(new BSplineSurface(1, 1,
            [default, new(1, 0, 0), new(1, 0, 0), new(2, 0, 0)], LinearKnots, LinearKnots), Unit);
        await Assert.That(line.TryEvaluatePointNormal(new(double.NaN, .5), out _, out _, out var badPoint)).IsFalse();
        await Assert.That(badPoint!.Kind).IsEqualTo(EvaluationFailureKind.Unevaluable);
        await Assert.That(badPoint.ToString()).IsEqualTo("cannot be evaluated: the surface at (NaN, 0.5)");
        await Assert.That(line.TryEvaluatePointNormal(new(.5, .5), out _, out _, out var noNormal)).IsFalse();
        await Assert.That(noNormal!.Kind).IsEqualTo(EvaluationFailureKind.Degenerate);
        await Assert.That(noNormal.ToString()).IsEqualTo("degenerate: no normal at the pole (0.5, 0.5)");

        foreach (var end in new[] { false, true })
        {
            Point3d[] controls = end ? [default, new(0, 1, 0), new(1, 0, 0), new(1, 0, 0)]
                : [default, default, new(1, 0, 0), new(1, 1, 0)];
            var triangular = SurfaceEvaluationPlan.Create(new BSplineSurface(1, 1, controls, LinearKnots, LinearKnots), Unit);
            var u = end ? 1d : 0d;
            await Assert.That(triangular.TryEvaluatePointNormal(new(u, .5), out var point, out var normal, out var failure)).IsTrue();
            await Assert.That(failure).IsNull();
            await Assert.That(point).IsEqualTo(new Point3d(u, 0, 0));
            await Assert.That(normal).IsEqualTo(new Vector3d(0, 0, 1));
        }
    }

    [Test]
    public async Task Should_report_the_knot_range_refusal_separately_from_an_invalid_reach()
    {
        var sheet = new PeriodicSplineSurface3d(new BSplineSurface(1, 1,
            [default, new(0, 10, 0), new(10, 0, 0), new(10, 10, 0)], LinearKnots, LinearKnots));
        var native = (await SolidCoreReference.ReadObservations("periodic_surfaces", "TEDTOOLKIT_PERIODIC_SURFACES_SOLIDCORE_REFERENCE"))["near-bilinear"];
        var offset = 1 + 1e-5;
        await Assert.That(sheet.TryClassifyCollapsedIsocurvesNear(offset, .5, out var axes, out var good, 1e-3)).IsTrue();
        await Assert.That((double)axes).IsEqualTo(native[0]);
        await Assert.That(good).IsNull();
        await Assert.That(sheet.TryClassifyCollapsedIsocurvesNear(offset, .5, out _, out var outside)).IsFalse();
        await Assert.That(native[3]).IsEqualTo(-1d);
        await Assert.That(outside!.Kind).IsEqualTo(EvaluationFailureKind.OffRange);
        await Assert.That(outside.ToString().StartsWith("off the surface's range: OffRangeBeyondReach", StringComparison.Ordinal)).IsTrue();
        await Assert.That(sheet.TryClassifyCollapsedIsocurvesNear(.5, .5, out _, out var invalid, -1)).IsFalse();
        await Assert.That(invalid!.Kind).IsEqualTo(EvaluationFailureKind.Invalid);
        await Assert.That(invalid.ToString()).IsEqualTo("invalid geometry: pole classification: reach -1 is not a finite length");
        await Assert.That(sheet.TryClassifyCollapsedIsocurvesNear(double.MaxValue, .5, out _, out var overflow, 1)).IsFalse();
        await Assert.That(overflow!.ToString()).IsEqualTo("cannot be evaluated: pole classification: a shift onto the knot range is not finite");

        // W = 2 - u. Continuing to u = 2.5 crosses the zero denominator at 2.
        var rational = new PeriodicSplineSurface3d(new BSplineSurface(1, 1,
            [default, new(0, 1, 0), new(1, 0, 0), new(1, 1, 0)], LinearKnots, LinearKnots, [2, 2, 1, 1]));
        await Assert.That(rational.TryClassifyCollapsedIsocurvesNear(2.5, .5, out _, out var unproved, 100)).IsFalse();
        await Assert.That(unproved!.Kind).IsEqualTo(EvaluationFailureKind.Unevaluable);
        await Assert.That(rational.TryClassifyCollapsedIsocurvesNear(2.5, 1.1, out _, out var twoAxes, 100)).IsFalse();
        await Assert.That(twoAxes!.Kind).IsEqualTo(EvaluationFailureKind.OffRange);
        await Assert.That(twoAxes.Detail.Contains("rational net", StringComparison.Ordinal)).IsTrue();
    }
}
