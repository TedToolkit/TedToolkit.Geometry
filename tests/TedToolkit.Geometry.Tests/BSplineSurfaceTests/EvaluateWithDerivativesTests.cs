namespace TedToolkit.Geometry.Tests.BSplineSurfaceTests;

internal sealed class EvaluateWithDerivativesTests
{
    /// <summary>Uses the input U and V parameter widths for the partials of a bilinear saddle.</summary>
    [Test]
    public async Task Should_evaluate_a_bilinear_saddle_on_shifted_domains()
    {
        var surface = new BSplineSurface(
            1, 1, [new(0, 0, 0), new(0, 8, 0), new(4, 0, 0), new(4, 8, 12)], [-2, -2, 2, 2], [10, 10, 14, 14]);

        var (point, du, dv) = surface.EvaluateWithDerivatives(0, 12);

        await Assert.That(point).IsEqualTo(new Point3d(2, 4, 3));
        await Assert.That(du).IsEqualTo(new Vector3d(1, 0, 1.5));
        await Assert.That(dv).IsEqualTo(new Vector3d(0, 2, 1.5));
    }

    /// <summary>Differentiates an analytic rational bilinear patch whose weights vary along both axes.</summary>
    [Test]
    public async Task Should_apply_the_quotient_rule_in_both_directions()
    {
        var surface = new BSplineSurface(
            1, 1, [new(0, 0, 0), new(0, 1, 0), new(1, 0, 0), new(1, 1, 1)], [0, 0, 1, 1], [0, 0, 1, 1],
            [1, 2, 3, 8]);

        var (point, du, dv) = surface.EvaluateWithDerivatives(0.5, 0.5);

        await Assert.That(point.OffsetFrom(new(11.0 / 14, 10.0 / 14, 8.0 / 14)).Length).IsLessThan(1e-12);
        await Assert.That(du.Subtract(new(33.0 / 49, 2.0 / 49, 24.0 / 49)).Length).IsLessThan(1e-12);
        await Assert.That(dv.Subtract(new(2.0 / 49, 40.0 / 49, 32.0 / 49)).Length).IsLessThan(1e-12);
    }

    /// <summary>Uses the right U span at an interior crease while the V derivative remains continuous.</summary>
    [Test]
    public async Task Should_evaluate_the_right_partial_at_a_repeated_knot()
    {
        var surface = new BSplineSurface(
            2, 1,
            [
                new(0, 0, 0), new(0, 0, 1), new(1, 0, 0), new(1, 0, 1), new(2, 0, 0), new(2, 0, 1),
                new(2, 1.5, 0), new(2, 1.5, 1), new(2, 3, 0), new(2, 3, 1),
            ],
            [0, 0, 0, 0.5, 0.5, 1, 1, 1], [0, 0, 1, 1]);

        var (point, du, dv) = surface.EvaluateWithDerivatives(0.5, 0.25);

        await Assert.That(point).IsEqualTo(new Point3d(2, 0, 0.25));
        await Assert.That(du).IsEqualTo(new Vector3d(0, 6, 0));
        await Assert.That(dv).IsEqualTo(new Vector3d(0, 0, 1));
    }

    private static async Task AssertTriplet(Vector3d actual, double[] expected, string location)
    {
        await GeometryAssert.Close(actual.X, expected[0], $"{location} X");
        await GeometryAssert.Close(actual.Y, expected[1], $"{location} Y");
        await GeometryAssert.Close(actual.Z, expected[2], $"{location} Z");
    }
}
