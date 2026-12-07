namespace TedToolkit.Geometry.Tests.PolynomialRootsTests;

internal sealed class SolidCorePolynomialTests
{
    [Test]
    public async Task Should_match_native_degree_reduction_multiplicity_and_root_order()
    {
        var native = await SolidCoreReference.ReadObservations("polynomial_roots", "TEDTOOLKIT_POLYNOMIAL_ROOTS_REFERENCE");
        foreach (var (name, row) in native)
        {
            var coefficients = row[2..(2 + (int)row[1])];
            var expected = row[(2 + coefficients.Length)..];
            var roots = new[] { double.NaN, double.NaN, double.NaN, double.NaN };
            var count = PolynomialRoots.Solve(coefficients, roots, row[0]);
            await Assert.That(count).IsEqualTo(expected.Length).Because(name);
            for (var i = 0; i < count; i++)
            {
                await Assert.That(roots[i]).IsEqualTo(expected[i]).Within(1e-11).Because(name);
                if (name is not ("quartic-empty-resolvent" or "quadratic-roundoff"))
                {
                    var residual = coefficients[^1];
                    for (var j = coefficients.Length - 2; j >= 0; j--)
                        residual = residual * roots[i] + coefficients[j];
                    await Assert.That(Math.Abs(residual)).IsLessThan(1e-9).Because(name);
                }
            }
            for (var i = count; i < roots.Length; i++)
                await Assert.That(double.IsNaN(roots[i])).IsTrue().Because(name);
        }
    }
}
