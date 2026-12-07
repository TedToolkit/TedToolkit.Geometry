namespace TedToolkit.Geometry.Tests;

internal sealed class BernsteinFieldOperationsTests
{
    [Test]
    [Arguments("roots-two", .1875, -.3125, .1875)]
    [Arguments("roots-double", .25, -.25, .25)]
    [Arguments("roots-endpoints", 0d, .5, 0d)]
    [Arguments("roots-clear", 1d, 1d, 1d)]
    [Arguments("roots-flat", 0d, 1e-14, -1e-14)]
    public async Task Should_match_pinned_isolated_roots(string name, double a, double b, double c)
    {
        var expected = (await SplineImplicitFieldTests.ReadObservations())[name];
        await Assert.That(Bezier.TryFindBernsteinRoots([a, b, c], 1e-12, out var roots)).IsEqualTo(expected[0] == 1);
        await Assert.That(roots.Length).IsEqualTo(expected.Length - 1);
        for (var i = 0; i < roots.Length; i++)
            await Assert.That(roots[i]).IsEqualTo(expected[i + 1]).Within(1e-12);
    }

    [Test]
    [Arguments("line-u")]
    [Arguments("line-v")]
    [Arguments("line-reverse")]
    [Arguments("line-collapsed")]
    public async Task Should_match_pinned_tensor_restriction(string name)
    {
        var expected = (await SplineImplicitFieldTests.ReadObservations())[name];
        var polynomial = Source();
        var actual = name switch
        {
            "line-u" => polynomial.GetIsoparametricCoefficients(SurfaceParameterAxis.U, .31),
            "line-v" => polynomial.GetIsoparametricCoefficients(SurfaceParameterAxis.V, .63),
            "line-reverse" => polynomial.GetSegmentCoefficients(new(.9, .78), new(.15, .25)),
            "line-collapsed" => polynomial.GetSegmentCoefficients(new(.15, .25), new(.15, .25)),
            _ => throw new ArgumentOutOfRangeException(nameof(name)),
        };
        await CheckCoefficients(actual, expected);
    }

    [Test]
    [Arguments("divide-min-u", SurfaceBoundarySides.MinimumU, true, true)]
    [Arguments("divide-max-u", SurfaceBoundarySides.MaximumU, true, false)]
    [Arguments("divide-min-v", SurfaceBoundarySides.MinimumV, false, true)]
    [Arguments("divide-max-v", SurfaceBoundarySides.MaximumV, false, false)]
    public async Task Should_reconstruct_the_polynomial_after_dividing_a_zero_edge(string name, SurfaceBoundarySides side, bool u, bool low)
    {
        var expected = (await SplineImplicitFieldTests.ReadObservations())[name];
        var source = Source();
        var factor = new BernsteinSurfacePolynomial(u ? 1 : 0, u ? 0 : 1, low ? [0d, 1d] : [1d, 0d]);
        var factored = source.Multiply(factor);
        await Assert.That(factored.TryDivideBoundaryFactor(side, 0, out var result)).IsTrue();
        await Assert.That(result!.DegreeU).IsEqualTo(source.DegreeU);
        await Assert.That(result.DegreeV).IsEqualTo(source.DegreeV);
        await CheckCoefficients(result.Coefficients.ToArray(), expected);
        await CheckCoefficients(result.Multiply(factor).Coefficients.ToArray(), factored.Coefficients.ToArray());
        await Assert.That(source.TryDivideBoundaryFactor(side, 0, out _)).IsFalse();
    }

    private static BernsteinSurfacePolynomial Source() => new(2, 1, [.3, -.5, 1.7, .9, -1.2, .7]);

    private static async Task CheckCoefficients(double[] actual, double[] expected)
    {
        await Assert.That(actual.Length).IsEqualTo(expected.Length);
        for (var i = 0; i < actual.Length; i++)
            await Assert.That(actual[i]).IsEqualTo(expected[i]).Within(2e-14);
    }
}
