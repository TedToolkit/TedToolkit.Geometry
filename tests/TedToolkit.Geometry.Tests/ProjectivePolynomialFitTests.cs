namespace TedToolkit.Geometry.Tests;

internal sealed class ProjectivePolynomialFitTests
{
    private static readonly double[] Knots = [-2, -2, -2, 3, 3, 3];
    private static readonly double[] Fractions = [0, .13, .25, .43, .5, .7, .91, 1];
    private const double Tolerance = 2e-4;

    [Test]
    [Arguments("signed", -.25, 3, false)]
    [Arguments("zero-weight", 0d, 2, true)]
    public async Task Should_project_finite_spatial_curves_with_negative_or_zero_control_weights(string key, double weight, int degree,
        bool tangent)
    {
        var source = Source(weight);
        var result = source.ApproximateAsPolynomial(Tolerance, degree, constrainEndpointTangents: tangent);
        var reference = await LoftCircleMatchingTests.ReadNative();
        var native = reference[$"polynomial-fit-{key}"];
        if (weight == 0)
        {
            var status = reference["polynomial-fit-zero-weight-native-status"];
            await Assert.That(status[0]).IsEqualTo(1);
            await Assert.That(status[1]).IsEqualTo(0);
            var inserted = source.InsertKnot(.5);
            await Assert.That(inserted.ControlPoints.ToArray().All(control => control.Weight > 0)).IsTrue();
        }
        await Assert.That(result.Weights.IsEmpty).IsTrue();
        await Assert.That(result.DomainStart).IsEqualTo(native[0]);
        await Assert.That(result.DomainEnd).IsEqualTo(native[1]);
        await Assert.That(result.Degree).IsEqualTo(degree);
        for (var i = 0; i < Fractions.Length; i++)
        {
            var time = double.Lerp(result.DomainStart, result.DomainEnd, Fractions[i]);
            var p = result.Evaluate(time);
            await Assert.That(p.OffsetFrom(AdvancedSplineGeometryParityTests.ReadPoint(native, 3 + 3 * i)).Length)
                .IsLessThan(4 * Tolerance);
            await Assert.That(p.OffsetFrom(source.Evaluate(time)).Length).IsLessThan(2 * Tolerance);
        }
        if (tangent)
        {
            var first = result.EvaluateWithDerivative(result.DomainStart).Derivative;
            var last = result.EvaluateWithDerivative(result.DomainEnd).Derivative;
            await Assert.That(first.Subtract(AdvancedSplineGeometryParityTests.ReadVector(native, 27)).Length).IsLessThan(2e-12);
            await Assert.That(last.Subtract(AdvancedSplineGeometryParityTests.ReadVector(native, 30)).Length).IsLessThan(2e-12);
        }
    }

    [Test]
    public async Task Should_return_a_planar_polynomial_for_a_planar_homogeneous_input()
    {
        var source = new HomogeneousBSplineCurve2d(2, [new(default, 1), new(new(.8, .4), -.25), new(new(1.4, .6), 1)], Knots);
        var result = source.ApproximateAsPolynomial(Tolerance, parameterization: SplineInterpolationParameterization.ChordLength,
            constrainEndpointTangents: true);
        var native = await LoftCircleMatchingTests.ReadNative();
        var observations = native["polynomial-fit-planar-signed"];
        await Assert.That(native["polynomial-fit-planar-dimension"][0]).IsEqualTo(0);
        await Assert.That(result.Degree).IsEqualTo(3);
        await Assert.That(result.DomainStart).IsEqualTo(observations[0]);
        await Assert.That(result.DomainEnd).IsEqualTo(observations[1]);
        ICurve3d embedded = result;
        for (var i = 0; i < Fractions.Length; i++)
        {
            var time = double.Lerp(result.DomainStart, result.DomainEnd, Fractions[i]);
            var point = embedded.Evaluate(time);
            await Assert.That(point.Z).IsEqualTo(0);
            await Assert.That(point.OffsetFrom(AdvancedSplineGeometryParityTests.ReadPoint(observations, 3 + 3 * i)).Length)
                .IsLessThan(4 * Tolerance);
        }
    }

    [Test]
    public async Task Should_fit_a_polynomial_planar_input_at_the_requested_degree()
    {
        var source = new BSplineCurve2d(2, [new(1, 2), new(2, 3), new(3, 1)], Knots);
        var fit = source.ApproximateAsPolynomial(Tolerance, degree: 3);
        await Assert.That(fit.Degree).IsEqualTo(3);
        foreach (var fraction in Fractions)
        {
            var u = double.Lerp(-2, 3, fraction);
            var point = fit.Evaluate(u);
            var expected = source.Evaluate(u);
            await Assert.That(point.X).IsEqualTo(expected.X).Within(2e-12);
            await Assert.That(point.Y).IsEqualTo(expected.Y).Within(2e-12);
        }
    }

    [Test]
    public async Task Should_preserve_the_fit_under_negative_homogeneous_rescaling()
    {
        var source = Source(-.25);
        var negated = new HomogeneousBSplineCurve(2, source.ControlPoints.ToArray()
            .Select(p => new HomogeneousPoint3d(p.Numerator.Scale(-2), -2 * p.Weight)).ToArray(), Knots);
        var expected = source.ApproximateAsPolynomial(Tolerance);
        var fit = negated.ApproximateAsPolynomial(Tolerance);
        foreach (var fraction in Fractions)
        {
            var u = double.Lerp(-2, 3, fraction);
            await Assert.That(fit.Evaluate(u).OffsetFrom(expected.Evaluate(u)).Length).IsLessThan(2e-12);
        }
    }

    [Test]
    public async Task Should_reject_a_pole_between_samples_and_honor_cancellation()
    {
        // The Bernstein weights give a double root at u = 1/4 in unit parameters.
        var pole = new HomogeneousBSplineCurve(2, [new(new(1, 0, 0), 1), new(new(1, 0, 0), -3), new(new(1, 0, 0), 9)], Knots);
        await Assert.That(pole.TryEvaluate(-2, out _)).IsTrue();
        await Assert.That(pole.TryEvaluate(3, out _)).IsTrue();
        await Assert.That(pole.TryEvaluate(-.75, out _)).IsFalse();
        await Assert.That(() => pole.ApproximateAsPolynomial(.05)).Throws<ArithmeticException>();
        await Assert.That(() => Source(0).ApproximateAsPolynomial(Tolerance, cancellationToken: new(true)))
            .Throws<OperationCanceledException>();
    }

    private static HomogeneousBSplineCurve Source(double middleWeight) =>
        new(2, [new(default, 1), new(new(.8, .4, .3), middleWeight), new(new(1.4, .6, -.7), 1)], Knots);
}
