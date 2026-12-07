namespace TedToolkit.Geometry.Tests;

internal sealed class PolynomialCurveFittingParityTests
{
    private static readonly Point3d Center = new(1, 2, 3);

    [Test]
    public async Task Should_match_the_native_control_count_tables_and_tolerance_clamps()
    {
        (int Degree, double Sweep, double Tolerance)[] samples =
        [
            (3, 90, .001), (2, 360, .1), (4, 45, 1), (2, 180, 1e-9),
            (2, 180, 1e-5), (3, 100, .003), (4, 246, .5), (4, 246, 2), (3, 100, .003),
        ];
        var native = (await LoftCircleMatchingTests.ReadNative())["polynomial-fit-table"];
        for (var i = 0; i < samples.Length; i++)
        {
            var (degree, sweep, tolerance) = samples[i];
            var custom = i == samples.Length - 1 ? CircularArc3d.GetPolynomialControlIndexFunction(3) : null;
            var count = Arc(0, sweep).EstimatePolynomialControlPointCount(tolerance, degree, custom);
            await Assert.That(count).IsEqualTo((int)native[i] + 1);
        }
        var customFunction = new BSplineSurfaceFunction(1, 1, [11, 11, 11, 11], [0, 0, 360, 360], [0, 0, 1, 1]);
        await Assert.That(Arc(0, 90).EstimatePolynomialControlPointCount(.01, 3, customFunction)).IsEqualTo(12);
    }

    [Test]
    [Arguments("quadratic-3", 2, 3, 10, 120)]
    [Arguments("quadratic-4", 2, 4, 10, 120)]
    [Arguments("cubic-4", 3, 4, 10, 120)]
    [Arguments("cubic-5", 3, 5, 10, 120)]
    [Arguments("quartic-5", 4, 5, 10, 120)]
    [Arguments("quartic-6", 4, 6, 10, 120)]
    [Arguments("wrapped", 4, 9, 300, 420)]
    [Arguments("full", 3, 15, 0, 360)]
    public async Task Should_match_the_polynomial_arc_control_net(string key, int degree, int count, int start, int end)
    {
        var arc = Arc(start, end);
        var fit = arc.ApproximateAsPolynomial(count, degree);
        await CheckArcFit(key, fit, count, degree);
        await Assert.That(fit.Evaluate(0).OffsetFrom(arc.Circle.Evaluate(arc.StartAngleRadians)).Length).IsLessThan(2e-12);
        await Assert.That(fit.Evaluate(1).OffsetFrom(arc.Circle.Evaluate(arc.EndAngleRadians)).Length).IsLessThan(2e-12);
        for (var i = 0; i <= 20; i++)
        {
            var radius = fit.Evaluate(i / 20d).OffsetFrom(Center).Length;
            await Assert.That(radius).IsEqualTo(2).Within(count == degree + 1 ? .4 : .05);
        }
    }

    [Test]
    public async Task Should_fit_exact_supplied_endpoints_and_the_arc_tangents()
    {
        var arc = Arc(10, 120);
        var start = arc.Circle.Evaluate(arc.StartAngleRadians).Along(new(.02, -.01, .05), 1);
        var end = arc.Circle.Evaluate(arc.EndAngleRadians).Along(new(-.01, .02, .05), 1);
        var fit = arc.ApproximateAsPolynomial(8, startPoint: start, endPoint: end);
        await CheckArcFit("endpoints", fit, 8, 3);
        await Assert.That(fit.Evaluate(0)).IsEqualTo(start);
        await Assert.That(fit.Evaluate(1)).IsEqualTo(end);
        var width = arc.EndAngleRadians - arc.StartAngleRadians;
        var tangent = new Vector3d(0, -Math.Sin(arc.StartAngleRadians), Math.Cos(arc.StartAngleRadians)).Scale(2 * width);
        await Assert.That(fit.EvaluateWithDerivative(0).Derivative.Subtract(tangent).Length).IsLessThan(2e-12);
    }

    [Test]
    [Arguments("inherited", 3, null, false)]
    [Arguments("chord", 3, SplineInterpolationParameterization.ChordLength, true)]
    [Arguments("tangent", 2, null, true)]
    [Arguments("linear", 1, null, false)]
    [Arguments("uniform", 3, SplineInterpolationParameterization.Uniform, false)]
    [Arguments("centripetal", 4, SplineInterpolationParameterization.Centripetal, true)]
    public async Task Should_match_spatial_and_rational_curve_fits_on_a_nonunit_domain(string key, int degree,
        SplineInterpolationParameterization? spacing, bool tangent)
    {
        var quarter = key is not "uniform" and not "centripetal";
        var source = quarter ? Quarter() : Spatial();
        var tolerance = degree == 1 ? 1e-3 : quarter ? 1e-4 : 2e-4;
        var fit = source.ApproximateAsPolynomial(tolerance, degree, spacing, tangent);
        var native = (await LoftCircleMatchingTests.ReadNative())[$"polynomial-fit-{key}"];
        await Assert.That(native[2]).IsEqualTo(0);
        await Assert.That(fit.Weights.IsEmpty).IsTrue();
        await Assert.That(fit.Degree).IsEqualTo(degree);
        await Assert.That(fit.DomainStart).IsEqualTo(native[0]);
        await Assert.That(fit.DomainEnd).IsEqualTo(native[1]);
        double[] fractions = [0, .13, .25, .43, .5, .7, .91, 1];
        for (var i = 0; i < fractions.Length; i++)
        {
            var parameter = double.Lerp(fit.DomainStart, fit.DomainEnd, fractions[i]);
            var p = fit.Evaluate(parameter, SplineKnotSide.Left);
            await Assert.That(p.OffsetFrom(AdvancedSplineGeometryParityTests.ReadPoint(native, 3 + 3 * i)).Length)
                .IsLessThan(4 * tolerance);
            if (spacing is null)
                await Assert.That(p.OffsetFrom(source.Evaluate(parameter)).Length).IsLessThan(2 * tolerance);
        }
        if (tangent)
        {
            var first = fit.EvaluateWithDerivative(fit.DomainStart).Derivative;
            var last = fit.EvaluateWithDerivative(fit.DomainEnd, SplineKnotSide.Left).Derivative;
            await Assert.That(first.Subtract(AdvancedSplineGeometryParityTests.ReadVector(native, 27)).Length).IsLessThan(.02);
            await Assert.That(last.Subtract(AdvancedSplineGeometryParityTests.ReadVector(native, 30)).Length).IsLessThan(.02);
            if (degree == 2 && spacing is null)
            {
                await Assert.That(first.Subtract(source.EvaluateWithDerivative(source.DomainStart).Derivative).Length).IsLessThan(2e-12);
                await Assert.That(last.Subtract(source.EvaluateWithDerivative(source.DomainEnd).Derivative).Length).IsLessThan(2e-12);
            }
        }
    }

    [Test]
    public async Task Should_refuse_invalid_arc_and_curve_fits_and_honor_cancellation()
    {
        var native = (await LoftCircleMatchingTests.ReadNative())["polynomial-fit-refusals"];
        await Assert.That(native.All(value => value == 1)).IsTrue();
        await Assert.That(() => CircularArc3d.GetPolynomialControlIndexFunction(1)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => Arc(0, 0).EstimatePolynomialControlPointCount(.1)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => Arc(0, 180).ApproximateAsPolynomial(3, 2)).Throws<ArithmeticException>();
        await Assert.That(() => Arc(0, 90).ApproximateAsPolynomial(3)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => Arc(0, 90).ApproximateAsPolynomial(int.MaxValue, 4)).Throws<ArgumentOutOfRangeException>();
        var quarter = Quarter();
        await Assert.That(() => quarter.ApproximateAsPolynomial(0, 3)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => quarter.ApproximateAsPolynomial(1e-20, 3)).Throws<ArithmeticException>();
        await Assert.That(() => quarter.ApproximateAsPolynomial(1e-3, 1, constrainEndpointTangents: true)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => quarter.ApproximateAsPolynomial(1e-4, 3, cancellationToken: new(true)))
            .Throws<OperationCanceledException>();
    }

    private static CircularArc3d Arc(double start, double end)
    {
        if (!Frame3d.TryCreate(Center, new(0, 1, 0), new(0, 0, 1), out var frame))
            throw new InvalidOperationException("The test circle frame is invalid.");
        return new(new(frame, 2), start * (Math.PI / 180), end * (Math.PI / 180));
    }

    private static BSplineCurve Quarter() => AdvancedSplineGeometryParityTests.Quarter().Reparameterize(new(-2, 3));

    private static BSplineCurve Spatial() => new(2,
        [default, new(1, 2, -1), new(2, 3, 2), new(3, -1, 3), new(5, 0, 1)],
        [-2, -2, -2, -.7, 1.1, 3, 3, 3], [1, .7, 1.3, 2, 1]);

    private static async Task CheckArcFit(string key, BSplineCurve fit, int count, int degree)
    {
        var native = (await LoftCircleMatchingTests.ReadNative())[$"polynomial-fit-{key}"];
        await Assert.That(fit.Degree).IsEqualTo(degree);
        await Assert.That(fit.ControlPoints.Length).IsEqualTo(count);
        await Assert.That(fit.Weights.IsEmpty).IsTrue();
        var knotCount = count + degree + 1;
        await Assert.That(native.Length).IsEqualTo(knotCount + 3 * count);
        for (var i = 0; i < knotCount; i++)
            await Assert.That(fit.Knots[i]).IsEqualTo(native[i]).Within(2e-13);
        for (var i = 0; i < count; i++)
            await Assert.That(fit.ControlPoints[i].OffsetFrom(AdvancedSplineGeometryParityTests.ReadPoint(native, knotCount + 3 * i)).Length)
                .IsLessThan(2e-11);
    }
}
