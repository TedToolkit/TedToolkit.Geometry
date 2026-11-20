using static TedToolkit.Geometry.Tests.SmlibReference;

namespace TedToolkit.Geometry.Tests.BSplineCurveTests;

internal sealed class EvaluateWithDerivativeTests
{
    /// <summary>Checks the analytic location and tangent at the midpoint of a rational quarter-circle.</summary>
    [Test]
    [Arguments(1.0)]
    [Arguments(1e-300)]
    [Arguments(1e300)]
    public async Task Should_evaluate_the_quarter_circle_with_uniformly_scaled_weights(double weightScale)
    {
        var diagonal = Math.Sqrt(0.5);
        var curve = new BSplineCurve(
            2, [new(1, 0, 0), new(1, 1, 0), new(0, 1, 0)], [0, 0, 0, 1, 1, 1],
            [weightScale, weightScale * diagonal, weightScale]);

        var (point, derivative) = curve.EvaluateWithDerivative(0.5);

        var component = 2 / (1 + diagonal);
        await AssertClose(point.X, diagonal, "quarter-circle point X");
        await AssertClose(point.Y, diagonal, "quarter-circle point Y");
        await AssertClose(derivative.X, -component, "quarter-circle derivative X");
        await AssertClose(derivative.Y, component, "quarter-circle derivative Y");
        await Assert.That(point.Z).IsEqualTo(0.0);
        await Assert.That(derivative.Z).IsEqualTo(0.0);
    }

    /// <summary>Uses the right span at a corner and the in-domain span at each endpoint.</summary>
    [Test]
    [Arguments(0.0, 4.0, 0.0)]
    [Arguments(0.499, 4.0, 0.0)]
    [Arguments(0.5, 0.0, 4.0)]
    [Arguments(1.0, 0.0, 4.0)]
    public async Task Should_use_the_documented_one_sided_derivative(double parameter, double dx, double dy)
    {
        var curve = new BSplineCurve(
            2, [new(0, 0, 0), new(1, 0, 0), new(2, 0, 0), new(2, 1, 0), new(2, 2, 0)],
            [0, 0, 0, 0.5, 0.5, 1, 1, 1]);

        var (_, derivative) = curve.EvaluateWithDerivative(parameter);

        await Assert.That(derivative).IsEqualTo(new Vector3d(dx, dy, 0));
    }

    /// <summary>Computes the line derivative per unit of the input parameter, even far from the origin.</summary>
    [Test]
    public async Task Should_preserve_the_line_derivative_after_translation()
    {
        const double translation = 1e14;
        var curve = new BSplineCurve(
            1, [new(translation, 2, 3), new(translation + 2, 6, 3)], [-2, -2, 2, 2]);

        var (point, derivative) = curve.EvaluateWithDerivative(1);

        await Assert.That(point).IsEqualTo(new Point3d(translation + 1.5, 5, 3));
        await Assert.That(derivative).IsEqualTo(new Vector3d(0.5, 1, 0));
    }

    /// <summary>Retains a true zero derivative at a stationary endpoint.</summary>
    [Test]
    public async Task Should_return_zero_when_the_curve_is_stationary()
    {
        var curve = new BSplineCurve(2, [new(1, 2, 3), new(1, 2, 3), new(3, 2, 3)], [0, 0, 0, 1, 1, 1]);

        var (point, derivative) = curve.EvaluateWithDerivative(0);

        await Assert.That(point).IsEqualTo(new Point3d(1, 2, 3));
        await Assert.That(derivative).IsEqualTo(default(Vector3d));
    }

    /// <summary>Compares every point and derivative sample against the pinned C++ SMLib implementation.</summary>
    [Test]
    public async Task Should_match_the_pinned_smlib_corpus()
    {
        var (fixtures, samples) = await LoadAsync<CurveFixture, SmlibSample>(
            "curves", "TEDTOOLKIT_GEOMETRY_SMLIB_REFERENCE");
        var curves = fixtures.ToDictionary(fixture => fixture.Id, fixture => fixture.CreateCurve());
        await Assert.That(samples.Select(sample => sample.CurveId).Distinct().Count()).IsEqualTo(curves.Count);
        await Assert.That(samples.Select(sample => (sample.CurveId, sample.Parameter)).Distinct().Count())
            .IsEqualTo(samples.Length);

        var maxPointError = 0.0;
        var maxDerivativeError = 0.0;
        var counts = samples.CountBy(sample => sample.CurveId).ToDictionary();
        foreach (var fixture in fixtures)
        {
            var curve = curves[fixture.Id];
            await Assert.That(curve.DomainStart).IsEqualTo(fixture.Knots[0]);
            await Assert.That(curve.DomainEnd).IsEqualTo(fixture.Knots[^1]);
            await Assert.That(counts[fixture.Id]).IsEqualTo(18 * (fixture.Knots.Length - 1) + 1);
        }

        foreach (var sample in samples)
        {
            var curve = curves[sample.CurveId];
            var (point, derivative) = curve.EvaluateWithDerivative(sample.Parameter);
            var location = FormattableString.Invariant($"{sample.CurveId} at u={sample.Parameter:R}");
            await Assert.That(curve.Evaluate(sample.Parameter)).IsEqualTo(point).Because(location);

            maxPointError = Math.Max(maxPointError, await AssertClose(point.X, sample.Point[0], $"{location} point X"));
            maxPointError = Math.Max(maxPointError, await AssertClose(point.Y, sample.Point[1], $"{location} point Y"));
            maxPointError = Math.Max(maxPointError, await AssertClose(point.Z, sample.Point[2], $"{location} point Z"));

            if (sample is { CurveId: "stationary-endpoint", Parameter: 0 })
            {
                // SmApiEvaluateCurve dispatches through SmCurve::Evaluate, whose default
                // replaces the true zero tangent with a tolerance-sized vector.
                await Assert.That(sample.Derivative[0] / 4.4e-12).IsEqualTo(1.0).Within(1e-12);
                await Assert.That(sample.Derivative[1]).IsEqualTo(0.0);
                await Assert.That(sample.Derivative[2]).IsEqualTo(0.0);
                await Assert.That(derivative).IsEqualTo(default(Vector3d));
                continue;
            }

            maxDerivativeError = Math.Max(maxDerivativeError, await AssertClose(derivative.X, sample.Derivative[0], $"{location} derivative X"));
            maxDerivativeError = Math.Max(maxDerivativeError, await AssertClose(derivative.Y, sample.Derivative[1], $"{location} derivative Y"));
            maxDerivativeError = Math.Max(maxDerivativeError, await AssertClose(derivative.Z, sample.Derivative[2], $"{location} derivative Z"));
        }

        Console.WriteLine(FormattableString.Invariant(
            $"Compared {samples.Length} samples from {curves.Count} curves. Maximum absolute component errors: point {maxPointError:E3}, derivative {maxDerivativeError:E3}."));
    }

    private sealed record CurveFixture(
        string Id, int Degree, double[][] ControlPoints, double[] Knots, int[] Multiplicities, double[]? Weights)
    {
        public BSplineCurve CreateCurve() => new(
            Degree,
            Array.ConvertAll(ControlPoints, point => new Point3d(point[0], point[1], point[2])),
            Knots.SelectMany((knot, index) => Enumerable.Repeat(knot, Multiplicities[index])).ToArray(),
            Weights);
    }

    private sealed record SmlibSample(string CurveId, double Parameter, double[] Point, double[] Derivative);
}
