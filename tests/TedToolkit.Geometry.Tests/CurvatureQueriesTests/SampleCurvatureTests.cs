namespace TedToolkit.Geometry.Tests;

internal sealed class SampleCurvatureTests
{
    /// <summary>Checks sample order and omission of stationary points using the pinned Rust observations.</summary>
    [Test]
    [Arguments("arc", 6)]
    [Arguments("cusp", 5)]
    [Arguments("crease", 3)]
    public async Task Should_match_native_curve_stations(string name, int count)
    {
        var actual = CurvatureSampleReference.Curve(name).SampleCurvature(new(0, 1), count);
        await CurvatureSampleReference.Check($"curvature-{name}", actual);
    }

    /// <summary>Checks that zero requested stations return none and one station uses the start.</summary>
    [Test]
    [Arguments("empty", 0)]
    [Arguments("one", 1)]
    public async Task Should_match_the_native_low_station_counts(string name, int count)
    {
        var actual = CurvatureSampleReference.Curve("arc").SampleCurvature(new(0, 1), count);
        await CurvatureSampleReference.Check($"curvature-{name}", actual);
    }

    /// <summary>Checks that a circle's inward curvature is reciprocal to its radius at every sample.</summary>
    [Test]
    public async Task Should_return_radial_curvature_on_a_rational_circle_arc()
    {
        var samples = CurvatureSampleReference.Curve("arc").SampleCurvature(new(.13, .83), 17);
        foreach (var sample in samples)
        {
            var difference = sample.Curvature.Add(sample.Point.OffsetFrom(default).Scale(1d / 9));
            await Assert.That(difference.Length).IsLessThan(5e-15);
        }
    }

    /// <summary>Checks rejection of negative counts and an uninitialized sampling interval.</summary>
    [Test]
    public async Task Should_reject_invalid_sampling_arguments()
    {
        var curve = CurvatureSampleReference.Curve("arc");
        Action negative = () => curve.SampleCurvature(new(0, 1), -1);
        Action emptyInterval = () => curve.SampleCurvature(default, 2);
        await Assert.That(negative).Throws<ArgumentOutOfRangeException>();
        await Assert.That(emptyInterval).Throws<ArgumentOutOfRangeException>();
    }
}
