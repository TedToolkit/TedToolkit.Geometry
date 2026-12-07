namespace TedToolkit.Geometry.Tests;

internal sealed class ToothSplineCurveTests
{
    private static readonly Point2d[] Cubic = [new(0, 1), new(1, 2), new(3, -1), new(4, 8), new(6, 4), new(8, 7)];
    private static readonly double[] CubicKnots = [0, 0, 0, 0, 1, 1, 2, 2, 2, 2];
    private static readonly Point2d[] Quadratic = [new(0, 0), new(3, -2), new(4, 5), new(8, 9)];
    private static readonly Point2d[] Line = [new(2, 3), new(4, -2)];

    [Test]
    [Arguments("clamped")]
    [Arguments("unclamped")]
    [Arguments("overfull-end")]
    [Arguments("multiple-knot")]
    [Arguments("maximum-degree")]
    public async Task Should_match_the_domain_breaks_and_positions_of_the_native_curve(string key)
    {
        (ToothSplineCurve Curve, double[] Parameters) sample = key switch
        {
            "clamped" => (new(3, Cubic, CubicKnots), [double.NegativeInfinity, 0, .5, 1, 1.5, 2, double.PositiveInfinity]),
            "unclamped" => (new(2, Quadratic, [-2, -1, 0, 1, 2, 3, 4]), [-1, 0, .75, 1, 2, 3]),
            "overfull-end" => (new(2, Quadratic, [0, 0, 0, 0, 1, 1, 1]), [0, .5, 1]),
            "multiple-knot" => (new(2, Cubic.AsSpan(0, 5), [0, 0, 0, 1, 1, 2, 2, 2]), [0, .5, 1, 1.5, 2]),
            _ => (MaximumDegreeCurve(), [0, .5, 1]),
        };
        var (curve, parameters) = sample;
        var native = await ReadNative();
        await SplineSpaceTests.Match([curve.Domain.Min, curve.Domain.Max, .. curve.GetBreakParameters()], native[$"{key}-domain"], key);
        await SplineSpaceTests.Match([.. parameters.SelectMany(parameter => Coordinates(curve.Evaluate(parameter)))],
            native[$"{key}-points"], key);
        if (key == "clamped")
        {
            await Assert.That(curve.Evaluate(double.NegativeInfinity)).IsEqualTo(Cubic[0]);
            await Assert.That(curve.Evaluate(double.PositiveInfinity)).IsEqualTo(Cubic[^1]);
            await Assert.That(curve.FindSpan(1)).IsEqualTo(5);
        }
    }

    [Test]
    public async Task Should_refuse_discontinuous_invalid_and_unevaluable_inputs()
    {
        var native = await ReadNative();
        var checks = new Action[]
        {
            () => new ToothSplineCurve(0, Line, [0, 1, 2]),
            () => new ToothSplineCurve(1, Line, [0, 0, 2]),
            () => new ToothSplineCurve(1, Line, [0, 1, 0, 2]),
            () => new ToothSplineCurve(1, Line, [0, 1, 1, 2]),
            () => new ToothSplineCurve(2, Cubic, [0, 0, 0, 1, 1, 1, 2, 2, 2]),
            () => new ToothSplineCurve(1, [new(2, 3), new(double.NaN, -2)], [0, 0, 2, 2]),
        };
        await SplineSpaceTests.Match(Enumerable.Repeat(1d, checks.Length + 2).ToArray(), native["refusals"], "refusals");
        foreach (var check in checks)
            await Assert.That(check).Throws<ArgumentException>();
        await Assert.That(() => new ToothSplineCurve(1, Line, [0, 0, 2, 2]).Evaluate(double.NaN)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => new ToothSplineCurve(1, Line, [0, 0, 1e-26, 1e-26]).Evaluate(0.5e-26)).Throws<ArithmeticException>();
        await Assert.That(() => new ToothSplineCurve(1, new Point2d[ToothSplineCurve.MaximumControlPoints + 1], [])).Throws<ArgumentException>();
    }

    [Test]
    [Arguments("cubic-span")]
    [Arguments("cubic-stretch")]
    [Arguments("cubic-second-span")]
    [Arguments("linear-span")]
    [Arguments("maximum-degree-span")]
    public async Task Should_enclose_native_first_and_second_derivatives_on_the_span(string key)
    {
        var curve = key switch
        {
            "linear-span" => new ToothSplineCurve(1, Line, [0, 0, 2, 2]),
            "maximum-degree-span" => MaximumDegreeCurve(),
            _ => new ToothSplineCurve(3, Cubic, CubicKnots),
        };
        var samples = (await ReadNative())[key];
        var span = curve.FindSpan(samples[0]);
        var whole = curve.GetSpanDerivativeBounds(span);
        var bounds = key == "cubic-stretch" ? curve.GetStretchDerivativeBounds(span, .2, .35) : whole;
        for (var i = 0; i < samples.Length; i += 7)
        {
            var point = curve.Evaluate(samples[i]);
            await SplineSpaceTests.Match(Coordinates(point), samples[(i + 1)..(i + 3)], key);
            await Encloses(bounds.First.X, samples[i + 3]);
            await Encloses(bounds.First.Y, samples[i + 4]);
            await Encloses(bounds.Second.X, samples[i + 5]);
            await Encloses(bounds.Second.Y, samples[i + 6]);
            await Assert.That(Math.Sqrt(samples[i + 5] * samples[i + 5] + samples[i + 6] * samples[i + 6]))
                .IsLessThanOrEqualTo(bounds.MaximumAcceleration + 1e-10);
        }
        if (key == "cubic-stretch")
            await Assert.That(bounds.MaximumAcceleration).IsLessThan(whole.MaximumAcceleration);
        if (key == "linear-span")
        {
            await Assert.That(bounds.MaximumAcceleration).IsEqualTo(0);
            await Encloses(bounds.First.X, 1);
            await Encloses(bounds.First.Y, -2.5);
        }
    }

    [Test]
    public async Task Should_bound_eval_rounding_and_fall_back_for_a_narrow_stretch()
    {
        var curve = new ToothSplineCurve(3, Cubic, CubicKnots);
        const double middle = 0.5;
        var span = curve.FindSpan(middle);
        var rounding = curve.GetSpanEvaluationError(span);
        var point = curve.Evaluate(middle);
        await Assert.That(point.DistanceTo(new(1.9375, .9375))).IsLessThanOrEqualTo(rounding);
        await Assert.That(rounding).IsGreaterThanOrEqualTo(16 * CertifiedGeometry.Gamma(40));
        await Assert.That(curve.GetSpanEvaluationError(-1)).IsEqualTo(double.PositiveInfinity);
        var whole = curve.GetSpanDerivativeBounds(span);
        var narrow = curve.GetStretchDerivativeBounds(span, middle, Math.BitIncrement(middle));
        await Assert.That(narrow.MaximumAcceleration).IsEqualTo(whole.MaximumAcceleration);
        await Assert.That(curve.GetStretchDerivativeBounds(span, middle, middle).MaximumAcceleration).IsEqualTo(double.PositiveInfinity);
    }

    private static ToothSplineCurve MaximumDegreeCurve()
    {
        var width = ToothSplineCurve.MaximumDegree + 1;
        var controls = Enumerable.Range(0, width).Select(i => new Point2d(i, i * i)).ToArray();
        var knots = new double[2 * width];
        knots.AsSpan(width).Fill(1);
        return new(ToothSplineCurve.MaximumDegree, controls, knots);
    }

    private static double[] Coordinates(Point2d point) => [point.X, point.Y];

    private static async Task Encloses(RoundedInterval range, double sampledDerivative)
    {
        const double jetRoundoffAllowance = 1e-10;
        await Assert.That(sampledDerivative).IsGreaterThanOrEqualTo(range.Low - jetRoundoffAllowance);
        await Assert.That(sampledDerivative).IsLessThanOrEqualTo(range.High + jetRoundoffAllowance);
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("tooth_spline_curves", "TEDTOOLKIT_TOOTH_SPLINE_CURVES_REFERENCE");
}
