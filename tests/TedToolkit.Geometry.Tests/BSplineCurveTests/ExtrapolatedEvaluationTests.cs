namespace TedToolkit.Geometry.Tests.BSplineCurveTests;

internal sealed class ExtrapolatedEvaluationTests
{
    /// <summary>Compares end-span point and derivative evaluation with the pinned plan evaluator.</summary>
    [Test]
    [Arguments("polynomial")]
    [Arguments("rational")]
    [Arguments("stationary")]
    [Arguments("unclamped")]
    public async Task Should_extrapolate_the_end_span_and_preserve_interior_knot_sides(string name)
    {
        var native = await SolidCoreReference.ReadObservations("prepared_geometry", "TEDTOOLKIT_PREPARED_GEOMETRY_REFERENCE");
        var values = native["curve-" + name];
        var curve = Create(name);
        for (var index = 0; index < values.Length;)
        {
            var t = values[index++];
            var hasValue = values[index++] == 1;
            if (!hasValue)
            {
                await Assert.That(() => curve.EvaluateExtrapolated(t)).Throws<ArithmeticException>();
                await Assert.That(() => curve.EvaluateExtrapolatedWithDerivative(t)).Throws<ArithmeticException>();
                continue;
            }

            var left = curve.EvaluateExtrapolatedWithDerivative(t, SplineKnotSide.Left);
            var right = curve.EvaluateExtrapolatedWithDerivative(t);
            var expected = new Point3d(values[index], values[index + 1], values[index + 2]);
            var before = new Vector3d(values[index + 3], values[index + 4], values[index + 5]);
            var after = new Vector3d(values[index + 6], values[index + 7], values[index + 8]);
            index += 9;
            await Assert.That(left.Point.OffsetFrom(expected).Length).IsLessThanOrEqualTo(2e-12);
            await Assert.That(right.Point.OffsetFrom(expected).Length).IsLessThanOrEqualTo(2e-12);
            await Assert.That(curve.EvaluateExtrapolated(t)).IsEqualTo(right.Point);
            await Assert.That(left.Derivative.Subtract(before).Length).IsLessThanOrEqualTo(2e-12);
            await Assert.That(right.Derivative.Subtract(after).Length).IsLessThanOrEqualTo(2e-12);
        }

        await Assert.That(() => curve.Evaluate(curve.DomainEnd + 1)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => curve.EvaluateExtrapolated(double.NaN)).Throws<ArgumentOutOfRangeException>();
    }

    private static BSplineCurve Create(string name) => name switch
    {
        "polynomial" => new(2, [new(0, 0, 0), new(.75, 1.4, .2), new(1.5, .2, .4), new(2, -1, .5), new(3, .8, .7)],
            [0, 0, 0, .5, .5, 1, 1, 1]),
        "rational" => new(1, [new(2, 1, 0), new(5, -1, 2)], [0, 0, 1, 1], [1, 2]),
        "stationary" => new(1, [new(2, 1, 0), new(2, 1, 0)], [0, 0, 1, 1], [1, 2]),
        "unclamped" => BSplineCurve.CreateUnclamped(2, [new(0, 0, 0), new(1, 2, 0), new(2, 1, 1), new(3, 4, 2)],
            [-1, 0, .2, .7, 1.1, 2, 3]),
        _ => throw new ArgumentException("Unknown curve fixture.", nameof(name)),
    };
}
