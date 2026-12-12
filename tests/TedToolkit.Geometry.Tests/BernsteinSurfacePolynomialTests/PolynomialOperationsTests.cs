namespace TedToolkit.Geometry.Tests.BernsteinSurfacePolynomialTests;

internal sealed class PolynomialOperationsTests
{
    private static readonly double[] Samples = [0, .2, .5, .7, 1];

    /// <summary>Compares the scalar operations over the unit square and checks the product's coefficient bound.</summary>
    [Test]
    public async Task Should_match_solidcore_for_scalar_polynomial_operations()
    {
        var reference = await ReadReference();
        var (p, q) = CreatePair();
        var product = p.Multiply(q);
        var elevated = p.ElevateDegree(4, 3);
        var combined = p.AddScaled(q, -.7);
        var (min, max) = product.CoefficientBounds;
        await Match(product.Coefficients.ToArray(), reference["product-controls"]);
        await Match(elevated.Coefficients.ToArray(), reference["elevation-controls"]);
        await Match(combined.Coefficients.ToArray(), reference["sum-controls"]);
        await Match([min, max, product.MaximumAbsoluteCoefficient], reference["product-bounds"]);

        var (leftU, rightU) = product.Split(SurfaceParameterAxis.U, .3);
        var (leftV, rightV) = product.Split(SurfaceParameterAxis.V, .4);
        var crop = product.Restrict(new(.1, .6), new(.2, .9));
        var results = new List<double>();
        BernsteinSurfacePolynomial[] surfaces = [product, product.Differentiate(SurfaceParameterAxis.U),
            product.Differentiate(SurfaceParameterAxis.V), leftU, rightU, leftV, rightV, crop];
        foreach (var u in Samples)
        foreach (var v in Samples)
        {
            var value = p.Evaluate(u, v) * q.Evaluate(u, v);
            await Assert.That(value).IsGreaterThanOrEqualTo(min);
            await Assert.That(value).IsLessThanOrEqualTo(max);
            results.AddRange(surfaces.Select(surface => surface.Evaluate(u, v)));
        }
        await Match(results, reference["square-samples"]);
    }

    /// <summary>Checks degree-zero axes and the maximum degree, including refusal beyond that limit.</summary>
    [Test]
    public async Task Should_preserve_extreme_degrees_and_refuse_an_oversized_product()
    {
        var reference = await ReadReference();
        const int degree = BernsteinSurfacePolynomial.MaximumDegree;
        var wide = new BernsteinSurfacePolynomial(0, degree, Values(0, degree, (_, j) => 1 + .01 * j));
        var tall = new BernsteinSurfacePolynomial(degree, 0, Values(degree, 0, (i, _) => 1 - .01 * i));
        BernsteinSurfacePolynomial[] inputs = [BernsteinSurfacePolynomial.Constant(2.5), wide, tall];
        var results = inputs.SelectMany(polynomial =>
        {
            var crop = polynomial.Restrict(new(.1, .9), new(.2, .8));
            return Samples.Select(x => crop.Evaluate(x, 1 - x));
        }).ToArray();
        await Match(results, reference["extreme-degrees"]);

        await Assert.That(() => new BernsteinSurfacePolynomial(1, 1, new double[3])).Throws<ArgumentException>();
        await Assert.That(() => new BernsteinSurfacePolynomial(degree + 1, 0, [])).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => tall.Multiply(new(1, 0, [1, 1]))).Throws<ArgumentOutOfRangeException>();
        await Match([1d, 1d, 1d], reference["invalid"]);
        await Assert.That(wide.Differentiate(SurfaceParameterAxis.U).Evaluate(.5, .5)).IsEqualTo(0d);
        await Assert.That(tall.Differentiate(SurfaceParameterAxis.V).Evaluate(.5, .5)).IsEqualTo(0d);
    }

    [Test]
    public async Task Should_use_the_native_product_and_de_Casteljau_operation_order()
    {
        var native = await ReadReference();
        var a = new BernsteinSurfacePolynomial(2, 2, [.25, -.5, 1.75, -.75, .625, 4, 1.25, .875, -1.5]);
        var b = new BernsteinSurfacePolynomial(2, 2, [1.625, .375, .75, -.25, 1.875, -1.25, -2.5, .75, 1.375]);
        var product = a.Multiply(b);
        await MatchBits(product.Coefficients.ToArray(), native["ordered-product"]);
        await MatchBits([a.Evaluate(.3, .4), b.Evaluate(.6, .8), product.Evaluate(.2, .65)], native["ordered-evaluation"]);
        await MatchBits(a.Split(SurfaceParameterAxis.V, .3).After.Coefficients.ToArray(), native["ordered-split"]);

        static async Task MatchBits(double[] actual, double[] expected)
        {
            await Assert.That(actual.Length).IsEqualTo(expected.Length);
            for (var i = 0; i < actual.Length; i++)
                await Assert.That(BitConverter.DoubleToInt64Bits(actual[i])).IsEqualTo(BitConverter.DoubleToInt64Bits(expected[i]))
                    .Because($"coefficient or sample {i}");
        }
    }

    internal static Task<IReadOnlyDictionary<string, double[]>> ReadReference() =>
        SolidCoreReference.ReadObservations("bernstein_surface", "TEDTOOLKIT_BERNSTEIN_SURFACE_REFERENCE");

    internal static (BernsteinSurfacePolynomial First, BernsteinSurfacePolynomial Second) CreatePair() =>
        (new(2, 1, Values(2, 1, (i, j) => 1.5 * i - j + .25)),
         new(1, 3, Values(1, 3, (i, j) => Math.Sin(i + 2 * j))));

    internal static async Task Match(IReadOnlyList<double> actual, IReadOnlyList<double> expected)
    {
        await Assert.That(actual.Count).IsEqualTo(expected.Count);
        for (var i = 0; i < actual.Count; i++)
            await Assert.That(actual[i]).IsEqualTo(expected[i]).Within(2e-12).Because($"coefficient or sample {i}");
    }

    private static double[] Values(int u, int v, Func<int, int, double> create) =>
        Enumerable.Range(0, u + 1).SelectMany(i => Enumerable.Range(0, v + 1).Select(j => create(i, j))).ToArray();
}
