namespace TedToolkit.Geometry.Tests;

internal sealed class SampleFaceIsoCurvatureTests
{
    /// <summary>Checks circumferential curvature, singular pole omission, and the span at a repeated knot.</summary>
    [Test]
    [Arguments("cylinder", SurfaceParameterAxis.U)]
    [Arguments("pole", SurfaceParameterAxis.V)]
    [Arguments("crease", SurfaceParameterAxis.U)]
    public async Task Should_match_native_isoparametric_stations(string name, SurfaceParameterAxis axis)
    {
        var body = CurvatureSampleReference.Face(CurvatureSampleReference.Surface(name));
        var samples = body.SampleFaceIsoCurvature(new(0), axis, .5, 0, 1, 5);
        await CurvatureSampleReference.Check($"iso-{name}", samples);
    }

    /// <summary>Checks that descending axial sampling keeps sample order and has zero normal curvature.</summary>
    [Test]
    public async Task Should_match_a_reversed_native_sampling_span()
    {
        var body = CurvatureSampleReference.Face(CurvatureSampleReference.Surface("cylinder"));
        var samples = body.SampleFaceIsoCurvature(new(0), SurfaceParameterAxis.V, .25, .8, .2, 4);
        await CurvatureSampleReference.Check("iso-cylinder-reverse-v", samples);
        await Assert.That(samples[0].Point.Z).IsGreaterThan(samples[^1].Point.Z);
        await Assert.That(samples.Max(s => s.Curvature.Length)).IsLessThan(1e-14);
    }

    /// <summary>Checks that a nonfinite fixed parameter is rejected even when no stations are requested.</summary>
    [Test]
    public async Task Should_validate_the_parameter_before_returning_an_empty_comb()
    {
        var body = CurvatureSampleReference.Face(CurvatureSampleReference.Surface("cylinder"));
        var reference = await CurvatureSampleReference.Read();
        await Assert.That(reference["iso-invalid"].Single()).IsEqualTo(1d);
        Action evaluate = () => body.SampleFaceIsoCurvature(new(0), SurfaceParameterAxis.U, double.PositiveInfinity, 0, 1, 0);
        await Assert.That(evaluate).Throws<ArgumentOutOfRangeException>();
    }
}
