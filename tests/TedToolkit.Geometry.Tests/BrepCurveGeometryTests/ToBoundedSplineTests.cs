namespace TedToolkit.Geometry.Tests.BrepCurveGeometryTests;

internal sealed class ToBoundedSplineTests
{
    /// <summary>Preserves the exact rational trim and its parameterization through nested subdivision and reversal.</summary>
    [Test]
    [Arguments(0.15, 0.9)]
    [Arguments(0.9, 0.15)]
    public async Task Should_preserve_a_nested_trim_when_the_spans_are_reparameterized(double from, double to)
    {
        var curve = new BSplineCurve(2, [new(0, 0, 0), new(1, 3, 0), new(2, -2, 0), new(3, 0, 0)],
            [4, 4, 4, 6, 8, 8, 8], [1, .61, 1.7, .85]);
        var trim = new NormalizedCurveSpan(new NormalizedCurveSpan(new BoundedUvCurve(curve, new(4.1, 7.9)), .03, .97), from, to);
        var domain = new ParameterInterval(.17, .84);
        var bounded = BrepCurveGeometry.ToBoundedSpline(trim, domain, 0);
        await Assert.That(bounded.Degree).IsEqualTo(curve.Degree);
        await Assert.That(bounded.Weights.Length).IsGreaterThan(0);
        await Assert.That(bounded.DomainStart).IsEqualTo(domain.Min);
        await Assert.That(bounded.DomainEnd).IsEqualTo(domain.Max);
        for (var i = 0; i <= 20; i++)
        {
            var t = domain.Evaluate(i / 20d);
            var expected = trim.EvaluateJet(t, SplineKnotSide.Right);
            var actual = bounded.EvaluateJet(t, SplineKnotSide.Right);
            await Assert.That(actual.Position.OffsetFrom(expected.Position).Length).IsLessThan(1e-13);
            await Assert.That(actual.FirstDerivative.Subtract(expected.FirstDerivative).Length).IsLessThan(1e-11);
        }
    }
}
