namespace TedToolkit.Geometry.Tests;

internal sealed class CertifiedInterpolationBoundTests
{
    /// <summary>Checks exact samples, misses, and unclamped endpoint evaluation against SolidCore.</summary>
    [Test]
    [Arguments("on")]
    [Arguments("off")]
    [Arguments("empty")]
    [Arguments("periodic")]
    [Arguments("subnormal")]
    public async Task Should_certify_all_sampled_point_distances(string name)
    {
        var line = new BSplineCurve(1, [default, new(1, 0, 0)], [0, 0, 1, 1]);
        var tiny = new BSplineCurve(1, [default, new(1e-309, 0, 0)], [0, 0, 1, 1]);
        var periodic = BSplineCurve.CreateUnclamped(3,
            [default, new(10, 0, 0), new(10, 10, 0), new(0, 10, 0), default, new(10, 0, 0), new(10, 10, 0)],
            [.. Enumerable.Range(0, 11).Select(i => (i - 3) / 4d)]);
        var start = new Point3d(50d / 6, 10d / 6, 0);
        (BSplineCurve Curve, double[] Parameters, Point3d[] Points) sample = name switch
        {
            "off" => (line, [.25, 1], [new(.25, .5, 0), new(1, 0, 0)]),
            "empty" => (line, [], []),
            "periodic" => (periodic, [0, 1], [start, start]),
            "subnormal" => (tiny, [0], [new(0, 1e-309, 0)]),
            _ => (line, [.25, 1], [new(.25, 0, 0), new(1, 0, 0)]),
        };
        var native = (await ReadNative())[$"interp-{name}"].Single();
        var bound = sample.Curve.GetCertifiedInterpolationBound(sample.Parameters, sample.Points);

        if (name == "subnormal")
        {
            await Assert.That(bound).IsGreaterThanOrEqualTo(1e-309);
            await Assert.That(Math.Abs(bound - native)).IsLessThanOrEqualTo(native * 1e-10);
        }
        else
            await Assert.That(bound).IsEqualTo(native).Within(2e-14);
        for (var i = 0; i < sample.Parameters.Length; i++)
            await Assert.That(sample.Curve.Evaluate(sample.Parameters[i]).OffsetFrom(sample.Points[i]).Length).IsLessThanOrEqualTo(bound);
    }

    /// <summary>Checks refusal of mispaired samples, nonfinite data, and rational splines.</summary>
    [Test]
    public async Task Should_refuse_invalid_samples_and_rational_curves()
    {
        var line = new BSplineCurve(1, [default, new(1, 0, 0)], [0, 0, 1, 1]);
        var rational = new BSplineCurve(1, [default, new(1, 0, 0)], [0, 0, 1, 1], [1, 2]);
        await Assert.That((await ReadNative())["interp-invalid"].All(value => value == 1)).IsTrue();
        Action mispaired = () => line.GetCertifiedInterpolationBound([], [default]);
        Action invalidParameter = () => line.GetCertifiedInterpolationBound([double.NaN], [default]);
        Action invalidPoint = () => line.GetCertifiedInterpolationBound([0], [new(double.PositiveInfinity, 0, 0)]);
        Action weighted = () => rational.GetCertifiedInterpolationBound([0], [default]);
        await Assert.That(mispaired).Throws<ArgumentException>();
        await Assert.That(invalidParameter).Throws<ArgumentOutOfRangeException>();
        await Assert.That(invalidPoint).Throws<ArgumentException>();
        await Assert.That(weighted).Throws<ArgumentException>();
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("geometric_queries", "TEDTOOLKIT_GEOMETRIC_QUERIES_REFERENCE");
}
