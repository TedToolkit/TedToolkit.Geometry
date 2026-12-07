namespace TedToolkit.Geometry.Tests;

internal sealed class TightIntervalTests
{
    [Test]
    [Arguments("interval-add")]
    [Arguments("interval-add-zero")]
    [Arguments("interval-product")]
    [Arguments("interval-product-one")]
    [Arguments("interval-product-zero")]
    [Arguments("interval-divide")]
    [Arguments("interval-divide-one")]
    [Arguments("interval-divide-point")]
    [Arguments("interval-divide-singular")]
    [Arguments("interval-subtract-point")]
    [Arguments("interval-subtract-range")]
    [Arguments("interval-whole-zero")]
    [Arguments("interval-overflow")]
    public async Task Should_enclose_one_ulp_and_keep_exact_identities(string name)
    {
        var native = await SolidCoreReference.ReadObservations("projected_residual", "TEDTOOLKIT_PROJECTED_RESIDUAL_REFERENCE");
        var row = native[name];
        var x = new RoundedInterval(.3, .7);
        var result = name switch
        {
            "interval-add" => ((RoundedInterval).1).TightAdd(.2),
            "interval-add-zero" => x.TightAdd(0),
            "interval-product" => new RoundedInterval(1, 2).TightMultiply(new(-3, .5)),
            "interval-product-one" => x.TightMultiply(1),
            "interval-product-zero" => x.TightMultiply(0),
            "interval-divide" => ((RoundedInterval)1).TightDivide(3),
            "interval-divide-one" => x.TightDivide(1),
            "interval-divide-point" => ((RoundedInterval).3).TightDivide(.3),
            "interval-divide-singular" => ((RoundedInterval)1).TightDivide(new(-1, 1)),
            "interval-subtract-point" => ((RoundedInterval).3).TightSubtract(.3),
            "interval-subtract-range" => x.TightSubtract(x),
            "interval-whole-zero" => new RoundedInterval(double.NegativeInfinity, double.PositiveInfinity).TightMultiply(0),
            "interval-overflow" => ((RoundedInterval)double.MaxValue).TightAdd(double.MaxValue),
            _ => throw new ArgumentOutOfRangeException(nameof(name)),
        };
        await Assert.That(result.IsFinite).IsEqualTo(row[0] == 1);
        await Assert.That(result.Low).IsEqualTo(row[0] == 1 ? row[1] : double.NegativeInfinity);
        await Assert.That(result.High).IsEqualTo(row[0] == 1 ? row[2] : double.PositiveInfinity);
    }
}
