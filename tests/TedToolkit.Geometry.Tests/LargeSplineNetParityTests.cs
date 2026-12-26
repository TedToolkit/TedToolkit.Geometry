// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests;

internal sealed class LargeSplineNetParityTests
{
    private static Bounds2d Unit => new(0, 0, 1, 1);

    [Test]
    public async Task Should_evaluate_the_aircraft_size_net_and_recover_its_boundary_parameter_curves()
    {
        // SolidCore eval/pcurve_tests.rs::a_net_of_869_by_515_points_evaluates_and_takes_its_pcurves.
        var surface = AffineNet(869, 515, 3);
        await Assert.That(surface.ControlPoints.Length).IsEqualTo(447535);
        if (!SurfaceEvaluationPlan.TryCreate(surface, Unit, out var plan, out var failure))
            throw new InvalidOperationException($"The dense spline evaluator refused the net: {failure}");
        await Assert.That(failure).IsNull();
        var tessellation = TessellationSurfaceChart.Create(SurfaceConverter.ToRecord(surface), Unit);
        foreach (var uv in new Point2d[] { new(0, 0), new(.1234, .8765), new(.5, .5), new(.999, .001), new(1, 1) })
        {
            await Assert.That(plan.TryEvaluateSecondDerivatives(uv, out var sample)).IsTrue();
            var expected = Map(uv.X, uv.Y);
            await Assert.That(sample.Position.OffsetFrom(expected).Length).IsLessThan(1e-9);
            await Assert.That(sample.DerivativeU.Subtract(new(1000, 0, 50)).Length).IsLessThan(1e-6);
            await Assert.That(sample.DerivativeV.Subtract(new(0, 600, 20)).Length).IsLessThan(1e-6);
            var mapped = tessellation.MapParameters(uv);
            await Assert.That(tessellation.Evaluator.Evaluate(mapped.X, mapped.Y).OffsetFrom(expected).Length).IsLessThan(1e-9);
        }

        var range = new ParameterInterval(0, 1);
        SurfaceParameterEdgeUse[] boundary =
        [
            new(new(surface.CreateIsoCurveAtV(0), range)),
            new(new(surface.CreateIsoCurveAtU(1), range)),
            new(new(surface.CreateIsoCurveAtV(1), range, IsReversed: true)),
            new(new(surface.CreateIsoCurveAtU(0), range, IsReversed: true)),
        ];
        if (!SurfaceParameterCurves.TryRecoverFittedLoop(surface, boundary, out var curves, 1e-7, Unit))
            throw new InvalidOperationException("The dense spline evaluator could not recover its boundary parameter curves.");
        await Assert.That(curves.Length).IsEqualTo(boundary.Length);
        for (var i = 0; i < curves.Length; i++)
        {
            var curve = curves[i];
            await Assert.That(curve.DomainStart).IsEqualTo(0d);
            await Assert.That(curve.DomainEnd).IsEqualTo(1d);
            for (var j = 0; j <= 64; j++)
                await CheckLift(j / 64d);
            var knots = curve switch
            {
                BSplineCurve2d spline => spline.Knots.ToArray(),
                HomogeneousBSplineCurve2d spline => spline.Knots.ToArray(),
                _ => [],
            };
            for (var k = 1; k < knots.Length; k++)
                if (knots[k] > knots[k - 1])
                    await CheckLift((knots[k] + knots[k - 1]) * .5);

            async Task CheckLift(double parameter)
            {
                var uv = curve.Evaluate(parameter);
                var expected = boundary[i].Edge.Curve.Evaluate(parameter);
                var actual = surface.Evaluate(uv.X, uv.Y);
                await Assert.That(actual.OffsetFrom(expected).Length).IsLessThan(1e-9);
            }
        }
    }

    [Test]
    public async Task Should_retain_a_dense_homogeneous_evaluator_in_a_form_chart()
    {
        var surface = ToHomogeneous(AffineNet(869, 515, 3));
        if (!SurfaceEvaluationPlan.TryCreate(surface, Unit, out var plan, out var failure))
            throw new InvalidOperationException($"The dense homogeneous evaluator refused the net: {failure}");
        var chart = new FormFillChart(surface);
        await Assert.That(ReferenceEquals(chart.Surface, surface)).IsTrue();
        await Assert.That(chart.Domain).IsEqualTo(Unit);
        var uv = new Point2d(.1234, .8765);
        var expected = Map(uv.X, uv.Y);
        await Assert.That(plan.TryEvaluateSecondDerivatives(uv, out var sample)).IsTrue();
        await Assert.That(sample.Position.OffsetFrom(expected).Length).IsLessThan(1e-9);
        await Assert.That(sample.DerivativeU.Subtract(new(1000, 0, 50)).Length).IsLessThan(1e-6);
        await Assert.That(sample.DerivativeV.Subtract(new(0, 600, 20)).Length).IsLessThan(1e-6);
        await Assert.That(chart.EvaluatePoint(uv).OffsetFrom(expected).Length).IsLessThan(1e-9);
    }

    [Test]
    public async Task Should_preserve_the_form_chart_storage_limits()
    {
        // The form tensor still limits its own knot vectors to 2^14 and its net to 2^20.
        var knotsBeyondChart = ConstantHomogeneous((1 << 14) - 1, 2);
        await Assert.That(() => new FormFillChart(knotsBeyondChart)).Throws<ArgumentException>();
        var pointsBeyondChart = ConstantHomogeneous(1025, 1024);
        await Assert.That(() => new FormFillChart(pointsBeyondChart)).Throws<ArgumentException>();
    }

    private static BSplineSurface AffineNet(int countU, int countV, int degree)
    {
        var knotsU = ClampedKnots(countU, degree);
        var knotsV = ClampedKnots(countV, degree);
        var controls = new Point3d[countU * countV];
        var uSites = Greville(knotsU, degree);
        var vSites = Greville(knotsV, degree);
        for (var i = 0; i < countU; i++)
            for (var j = 0; j < countV; j++)
                controls[i * countV + j] = Map(uSites[i], vSites[j]);
        return new(degree, degree, controls, knotsU, knotsV);
    }

    private static Point3d Map(double u, double v) => new(1000 * u, 600 * v, 50 * u + 20 * v);

    private static double[] Greville(double[] knots, int degree)
    {
        var sites = new double[knots.Length - degree - 1];
        for (var i = 0; i < sites.Length; i++)
        {
            var sum = 0d;
            for (var j = 1; j <= degree; j++)
                sum += knots[i + j];
            sites[i] = sum / degree;
        }
        return sites;
    }

    private static double[] ClampedKnots(int count, int degree)
    {
        var spans = count - degree;
        var knots = new double[count + degree + 1];
        for (var i = 1; i < spans; i++)
            knots[degree + i] = (double)i / spans;
        knots.AsSpan(count).Fill(1);
        return knots;
    }

    private static HomogeneousBSplineSurface ToHomogeneous(BSplineSurface surface)
    {
        var controls = new HomogeneousPoint3d[surface.ControlPoints.Length];
        for (var i = 0; i < controls.Length; i++)
            controls[i] = new(surface.ControlPoints[i].OffsetFrom(default), 1);
        return new(surface.DegreeU, surface.DegreeV, controls, surface.KnotsU, surface.KnotsV);
    }

    private static HomogeneousBSplineSurface ConstantHomogeneous(int countU, int countV)
    {
        var controls = new HomogeneousPoint3d[countU * countV];
        Array.Fill(controls, new HomogeneousPoint3d(default, 1));
        return new(1, 1, controls, ClampedKnots(countU, 1), ClampedKnots(countV, 1));
    }
}
