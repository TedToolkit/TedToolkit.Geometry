namespace TedToolkit.Geometry.Tests;

internal sealed class ScalarSplineEditingTests
{
    private static readonly double[] Samples = [0, .11, .22, .3, .4, .6, .72, .83, 1];
    private static readonly double[] CubicKnots = [0, 0, 0, 0, .4, 1, 1, 1, 1];

    [Test]
    public async Task Should_match_native_refinement_and_derivative_control_nets()
    {
        var source = new BSplineCurveFunction(3, [1, -2, 3, .5, 4], CubicKnots);
        var native = await LoftCircleMatchingTests.ReadNative();
        var refined = source.InsertKnots([.7, .4, .2, .7]);
        var first = source.Differentiate();
        var second = source.Differentiate(2);
        await CheckReference(refined, native["scalar-edit-refine"]);
        await CheckReference(first, native["scalar-edit-first"]);
        await CheckReference(second, native["scalar-edit-second"]);
        var derivative = new double[2];
        foreach (var t in Samples)
        {
            var expected = source.EvaluateDerivatives(t, derivative);
            await Assert.That(refined.Evaluate(t)).IsEqualTo(expected).Within(1e-13);
            await Assert.That(first.Evaluate(t)).IsEqualTo(derivative[0]).Within(1e-12);
            await Assert.That(second.Evaluate(t)).IsEqualTo(derivative[1]).Within(1e-11);
        }
        await Assert.That(source.Knots.SequenceEqual(CubicKnots)).IsTrue();
        await Assert.That(ReferenceEquals(source.InsertKnots([]), source)).IsTrue();
        await Assert.That(ReferenceEquals(source.Differentiate(0), source)).IsTrue();
    }

    [Test]
    public async Task Should_differentiate_the_unclamped_continuation_over_its_complete_domain()
    {
        var source = new BSplineCurveFunction(2, [1, 2, 8, 16], [0, 1, 2, 3, 4, 5, 6]);
        var first = source.Differentiate();
        var second = source.Differentiate(2);
        await Assert.That(first.Domain).IsEqualTo(source.Domain);
        await Assert.That(second.Domain).IsEqualTo(source.Domain);
        var jet = new double[2];
        var sides = new[] { SplineKnotSide.Left, SplineKnotSide.Right };
        foreach (var u in new[] { 0d, .5, 2, 2.5, 3, 4, 5.5, 6 })
            foreach (var side in sides)
            {
                source.EvaluateDerivatives(u, jet, side);
                await Assert.That(first.Evaluate(u, side)).IsEqualTo(jet[0]).Within(1e-13);
                await Assert.That(second.Evaluate(u, side)).IsEqualTo(jet[1]).Within(1e-13);
            }
    }

    [Test]
    [Arguments("multi")]
    [Arguments("smooth")]
    [Arguments("rescaled")]
    [Arguments("constant")]
    public async Task Should_match_the_native_compact_product_and_pointwise_values(string scenario)
    {
        var (left, right) = MakeScalarFactors(scenario);
        var result = left.Multiply(right);
        var native = (await LoftCircleMatchingTests.ReadNative())["scalar-product-" + scenario];
        await CheckReference(result, native);
        await Assert.That(result.Degree).IsEqualTo(left.Degree + right.Degree);
        foreach (var t in Samples)
        {
            var expected = left.Evaluate(left.Domain.Evaluate(t)) * right.Evaluate(right.Domain.Evaluate(t));
            await Assert.That(result.Evaluate(result.Domain.Evaluate(t))).IsEqualTo(expected).Within(1e-12);
        }
        if (scenario == "rescaled")
        {
            await Assert.That(result.Domain.Max).IsEqualTo(2);
            await Assert.That(right.Domain.Max).IsEqualTo(1);
        }
        if (scenario == "smooth")
        {
            var fromLeft = new double[2];
            var fromRight = new double[2];
            result.EvaluateDerivatives(.4, fromLeft, SplineKnotSide.Left);
            result.EvaluateDerivatives(.4, fromRight, SplineKnotSide.Right);
            await Assert.That(fromLeft[0]).IsEqualTo(fromRight[0]).Within(1e-12);
            await Assert.That(fromLeft[1]).IsEqualTo(fromRight[1]).Within(1e-11);
        }
    }

    [Test]
    [Arguments("numerator", false)]
    [Arguments("homogeneous", true)]
    public async Task Should_match_native_curve_products_and_weight_functions(string scenario, bool multiplyWeight)
    {
        var factor = new BSplineCurveFunction(2, [1, 2, .5], [0, 0, 0, 1, 1, 1]);
        var source = new HomogeneousBSplineCurve(2,
            [new(default, 1), new(new(2, 2, 2), 2), new(new(3, 0, 1), 1), new(new(4, 1, 0), 1)],
            [0, 0, 0, .5, 1, 1, 1]);
        var result = multiplyWeight ? factor.MultiplyHomogeneous(source) : factor.MultiplyNumerator(source);
        var native = (await LoftCircleMatchingTests.ReadNative())["scalar-product-" + scenario];
        await Assert.That(native.Length).IsEqualTo(result.Knots.Length + 4 * result.ControlPoints.Length);
        await Assert.That(result.Knots.SequenceEqual(native.AsSpan(0, result.Knots.Length))).IsTrue();
        var offset = result.Knots.Length;
        for (var i = 0; i < result.ControlPoints.Length; i++)
        {
            var expected = new Vector3d(native[offset], native[offset + 1], native[offset + 2]);
            await Assert.That(result.ControlPoints[i].Numerator.Subtract(expected).Length).IsLessThan(1e-12);
            await Assert.That(result.ControlPoints[i].Weight).IsEqualTo(native[offset + 3]).Within(1e-12);
            offset += 4;
        }
        foreach (var t in Samples)
        {
            var f = factor.Evaluate(t);
            var original = source.EvaluateHomogeneous(t);
            var actual = result.EvaluateHomogeneous(t);
            await Assert.That(actual.Numerator.Subtract(original.Numerator.Scale(f)).Length).IsLessThan(1e-12);
            await Assert.That(actual.Weight).IsEqualTo(original.Weight * (multiplyWeight ? f : 1)).Within(1e-12);
        }
    }

    [Test]
    public async Task Should_keep_distinct_breaks_and_support_signed_and_zero_weights()
    {
        var broken = new BSplineCurveFunction(0, [2, -3], [0, .4, 1]);
        var line = new BSplineCurveFunction(1, [1, 2], [0, 0, 1, 1]);
        var product = broken.Multiply(line);
        await Assert.That(product.Knots.SequenceEqual(new double[] { 0, 0, .4, .4, 1, 1 })).IsTrue();
        await Assert.That(product.Evaluate(.4, SplineKnotSide.Left)).IsEqualTo(2.8).Within(1e-14);
        await Assert.That(product.Evaluate(.4)).IsEqualTo(-4.2).Within(1e-14);
        await Assert.That(broken.InsertKnots([.2]).Evaluate(.3)).IsEqualTo(2);

        const double nearby = .4 + 5e-13;
        var a = new BSplineCurveFunction(2, [1, 2, -3, 4], [0, 0, 0, .4, 1, 1, 1]);
        var b = new BSplineCurveFunction(2, [-1, 0, 4, -2], [0, 0, 0, nearby, 1, 1, 1]);
        var close = a.Multiply(b);
        await Assert.That(close.Knots.Contains(.4) && close.Knots.Contains(nearby)).IsTrue();
        var t = (.4 + nearby) / 2;
        await Assert.That(close.Evaluate(t)).IsEqualTo(a.Evaluate(t) * b.Evaluate(t)).Within(1e-11);

        var signed = new BSplineCurveFunction(1, [-1, 1], [0, 0, 1, 1]);
        var point = new HomogeneousBSplineCurve(0, [new(new(2, -3, 1), 2)], [0, 1]);
        var scaled = signed.MultiplyHomogeneous(point);
        await Assert.That(scaled.EvaluateHomogeneous(0).Weight).IsEqualTo(-2);
        await Assert.That(scaled.EvaluateHomogeneous(.5).Weight).IsEqualTo(0);
        await Assert.That(scaled.TryEvaluate(.5, out _)).IsFalse();
        await Assert.That(signed.MultiplyNumerator(point).EvaluateHomogeneous(.5).Weight).IsEqualTo(2);
    }

    [Test]
    public async Task Should_refuse_the_pinned_invalid_refinement_derivative_and_product_inputs()
    {
        var native = (await LoftCircleMatchingTests.ReadNative())["scalar-edit-refusals"];
        await Assert.That(native.All(value => value == 1)).IsTrue();
        var source = new BSplineCurveFunction(3, [1, -2, 3, .5, 4], CubicKnots);
        await Assert.That(() => source.InsertKnots([0, .2])).Throws<ArgumentException>();
        await Assert.That(() => source.Differentiate(4)).Throws<ArgumentOutOfRangeException>();
        var broken = new BSplineCurveFunction(1, [1, 2, 3, 5], [0, 0, .4, .4, 1, 1]);
        await Assert.That(() => broken.Differentiate()).Throws<ArithmeticException>();
        var high = new BSplineCurveFunction(9, Enumerable.Repeat(1d, 10).ToArray(), new double[10].Concat(Enumerable.Repeat(1d, 10)).ToArray());
        await Assert.That(() => high.Multiply(high)).Throws<ArgumentException>();
    }

    private static (BSplineCurveFunction Left, BSplineCurveFunction Right) MakeScalarFactors(string scenario) => scenario switch
    {
        "multi" => (new(2, [1, -2, 3, .5], [0, 0, 0, .3, 1, 1, 1]),
            new(3, [2, 1, -1, .25, 3], [0, 0, 0, 0, .6, 1, 1, 1, 1])),
        "smooth" => (new(3, [1, -2, 3, .5, 4], CubicKnots),
            new(3, [2, 1, -1, .25, 3, -.6], [0, 0, 0, 0, .4, .72, 1, 1, 1, 1])),
        "rescaled" => (new(2, [1, 2, 0], [0, 0, 0, 2, 2, 2]), new(1, [1, 3], [0, 0, 1, 1])),
        _ => (new(0, [2], [0, 1]), new(1, [1, 3], [5, 5, 6, 6])),
    };

    private static async Task CheckReference(BSplineCurveFunction function, double[] native)
    {
        await Assert.That(native.Length).IsEqualTo(function.Knots.Length + function.Coefficients.Length + Samples.Length);
        await Assert.That(function.Knots.SequenceEqual(native.AsSpan(0, function.Knots.Length))).IsTrue();
        var offset = function.Knots.Length;
        for (var i = 0; i < function.Coefficients.Length; i++)
            await Assert.That(function.Coefficients[i]).IsEqualTo(native[offset++]).Within(1e-11);
        foreach (var t in Samples)
            await Assert.That(function.Evaluate(function.Domain.Evaluate(t))).IsEqualTo(native[offset++]).Within(1e-11);
    }
}
