namespace TedToolkit.Geometry.Tests;

internal sealed class GetCurvatureTests
{
    /// <summary>Checks curvature at a smooth midpoint, a zero tangent, and a repeated knot.</summary>
    [Test]
    [Arguments("arc")]
    [Arguments("cusp")]
    [Arguments("crease")]
    public async Task Should_match_single_native_curve_samples(string name)
    {
        var sample = CurvatureSampleReference.Curve(name).GetCurvature(.5);
        await CurvatureSampleReference.Check($"curvature-{name}-middle", sample is { } value ? [value] : []);
    }

    /// <summary>Checks that a nonfinite curve parameter fails before evaluation.</summary>
    [Test]
    public async Task Should_reject_nonfinite_parameters()
    {
        var reference = await CurvatureSampleReference.Read();
        await Assert.That(reference["curvature-invalid"].Single()).IsEqualTo(1d);
        Action evaluate = () => CurvatureSampleReference.Curve("arc").GetCurvature(double.NaN);
        await Assert.That(evaluate).Throws<ArgumentOutOfRangeException>();
    }
}
