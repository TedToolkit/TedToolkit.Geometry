namespace TedToolkit.Geometry.Tests;

internal sealed class ScalarSplineFunctionTests
{
    [Test]
    public async Task Should_match_the_pinned_quadratic_value_and_derivatives()
    {
        var curve = new BSplineCurveFunction(2, [1, 0, 2], [0, 0, 0, 1, 1, 1]);
        var pinned = (await LoftCircleMatchingTests.ReadNative())["scalar-curve-quadratic"];
        double[] parameters = [0, .25, .5, 1];
        var derivatives = new double[3];
        for (var i = 0; i < parameters.Length; i++)
        {
            var u = parameters[i];
            var value = curve.EvaluateDerivatives(u, derivatives);
            var first = i * 5;
            await Assert.That(curve.Evaluate(u)).IsEqualTo(pinned[first]).Within(1e-14);
            await Assert.That(value).IsEqualTo(pinned[first + 1]).Within(1e-14);
            await Assert.That(value).IsEqualTo(1 - 2 * u + 3 * u * u).Within(1e-14);
            for (var j = 0; j < derivatives.Length; j++)
                await Assert.That(derivatives[j]).IsEqualTo(pinned[first + 2 + j]).Within(1e-14);
            await Assert.That(derivatives[0]).IsEqualTo(6 * u - 2).Within(1e-14);
            await Assert.That(derivatives[1]).IsEqualTo(6).Within(1e-14);
            await Assert.That(derivatives[2]).IsEqualTo(0);
        }
    }

    [Test]
    public async Task Should_match_pinned_sided_values_and_continue_unclamped_spans()
    {
        var pinned = await LoftCircleMatchingTests.ReadNative();
        var broken = new BSplineCurveFunction(1, [1, -2, 3, 5], [0, 0, .5, .5, 1, 1]);
        var derivatives = new double[2];
        var breaks = pinned["scalar-curve-break"];
        foreach (var (side, offset) in new[] { (SplineKnotSide.Left, 0), (SplineKnotSide.Right, 4) })
        {
            await Assert.That(broken.Evaluate(.5, side)).IsEqualTo(breaks[offset]);
            await Assert.That(broken.EvaluateDerivatives(.5, derivatives, side)).IsEqualTo(breaks[offset + 1]);
            await Assert.That(derivatives[0]).IsEqualTo(breaks[offset + 2]);
            await Assert.That(derivatives[1]).IsEqualTo(0);
        }

        var unclamped = new BSplineCurveFunction(2, [1, 2, 8, 16], [0, 1, 2, 3, 4, 5, 6]);
        var row = pinned["scalar-curve-unclamped"];
        double[] sites = [0, .5, 2, 2.5, 4, 5.5, 6];
        for (var i = 0; i < sites.Length; i++)
        {
            var u = sites[i];
            var value = unclamped.EvaluateDerivatives(u, derivatives);
            var offset = i * 4;
            await Assert.That(value).IsEqualTo(row[offset + 1]).Within(1e-13);
            await Assert.That(unclamped.Evaluate(u)).IsEqualTo(value).Within(1e-13);
            await Assert.That(derivatives[0]).IsEqualTo(row[offset + 2]).Within(1e-13);
            await Assert.That(derivatives[1]).IsEqualTo(row[offset + 3]).Within(1e-13);
            if (u is 2 or 4)
            {
                // The native value shortcut selects a single control at an unclamped active end.
                await Assert.That(row[offset]).IsEqualTo(u == 2 ? 1 : 16);
                await Assert.That(value).IsEqualTo(u == 2 ? 1.5 : 12);
            }
            else
                await Assert.That(value).IsEqualTo(row[offset]).Within(1e-13);
        }
    }

    [Test]
    public async Task Should_match_tensor_product_values_and_independent_knot_sides()
    {
        var pinned = await LoftCircleMatchingTests.ReadNative();
        var surface = new BSplineSurfaceFunction(1, 1, [1, -2, 4, 8], [0, 0, 1, 1], [2, 2, 5, 5]);
        var bilinear = pinned["scalar-surface-bilinear"];
        var index = 0;
        foreach (var u in new[] { 0, .23, .71, 1 })
            foreach (var v in new[] { 2, 2.55, 4.2, 5 })
            {
                var t = (v - 2) / 3;
                var expected = (1 - u) * (1 - 3 * t) + u * (4 + 4 * t);
                var actual = surface.Evaluate(u, v);
                await Assert.That(actual).IsEqualTo(expected).Within(1e-14);
                await Assert.That(actual).IsEqualTo(bilinear[index++]).Within(1e-14);
            }

        var stepped = new BSplineSurfaceFunction(0, 1, [1, 2, 3, 4, 11, 12, 13, 14], [0, .5, 1], [0, 0, .4, .4, 1, 1]);
        var limits = pinned["scalar-surface-breaks"];
        index = 0;
        var sides = new[] { SplineKnotSide.Left, SplineKnotSide.Right };
        foreach (var sideU in sides)
            foreach (var sideV in sides)
                await Assert.That(stepped.Evaluate(.5, .4, sideU, sideV)).IsEqualTo(limits[index++]);
    }

    [Test]
    public async Task Should_preserve_immutable_coefficients_and_scale_tiny_derivatives()
    {
        var step = 16 * double.Epsilon;
        double[] values = [0, step];
        double[] knots = [0, 0, step, step];
        var curve = new BSplineCurveFunction(1, values, knots);
        values[1] = 0;
        knots[0] = -1;
        var derivatives = new double[1];
        await Assert.That(curve.EvaluateDerivatives(step / 2, derivatives)).IsEqualTo(step / 2);
        await Assert.That(derivatives[0]).IsEqualTo(1);
        await Assert.That(curve.Domain.Min).IsEqualTo(0);
        await Assert.That(curve.Domain.Max).IsEqualTo(step);
        await Assert.That(() => curve.Evaluate(-step)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => new BSplineCurveFunction(1, [1], [0, 0, 1, 1])).Throws<ArgumentException>();
        await Assert.That(() => new BSplineSurfaceFunction(1, 1, [1, 2, 3, double.NaN], [0, 0, 1, 1], [0, 0, 1, 1]))
            .Throws<ArgumentException>();
    }
}
