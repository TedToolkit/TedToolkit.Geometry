using TedToolkit.Geometry.Tests.BernsteinSurfacePolynomialTests;

namespace TedToolkit.Geometry.Tests.BernsteinSurfaceVectorTests;

internal sealed class VectorOperationsTests
{
    /// <summary>Compares vector operations for fields whose components have different degrees.</summary>
    [Test]
    public async Task Should_match_solidcore_for_vector_polynomial_operations()
    {
        var reference = await PolynomialOperationsTests.ReadReference();
        var (p, q) = PolynomialOperationsTests.CreatePair();
        var constant = BernsteinSurfacePolynomial.Constant(2.5);
        var first = new BernsteinSurfaceVector(p, q, constant);
        var second = new BernsteinSurfaceVector(q, constant, p);
        var dot = first.Dot(second);
        var cross = first.Cross(second);
        BernsteinSurfaceVector[] fields = [cross, first.Subtract(second), first.Multiply(dot),
            first.Differentiate(SurfaceParameterAxis.U), first.Differentiate(SurfaceParameterAxis.V),
            first.Restrict(new(.1, .6), new(.2, .9))];

        var results = new List<double>();
        foreach (var u in new[] { 0d, .2, .5, .7, 1 })
        {
            var v = 1 - u;
            var a = first.Evaluate(u, v);
            var b = second.Evaluate(u, v);
            await Assert.That(dot.Evaluate(u, v)).IsEqualTo(a.Dot(b)).Within(2e-12);
            await Assert.That(cross.Evaluate(u, v).Dot(a)).IsEqualTo(0).Within(2e-12);
            results.Add(dot.Evaluate(u, v));
            foreach (var field in fields)
            {
                var value = field.Evaluate(u, v);
                results.AddRange([value.X, value.Y, value.Z]);
            }
        }
        await PolynomialOperationsTests.Match(results, reference["vector"]);
    }
}
