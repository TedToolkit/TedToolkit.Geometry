using System.Text.Json;

namespace TedToolkit.Geometry.Tests;

internal sealed class MetricThreadGeometryTests
{
    private const string Fixture = "metric_thread_geometry";
    private const string Override = "TEDTOOLKIT_METRIC_THREAD_GEOMETRY_REFERENCE";

    [Test]
    [Arguments("m-coarse", MetricThreadForm.M, 10.0, 1.5)]
    [Arguments("m-fine", MetricThreadForm.M, 44.0, 1.0)]
    [Arguments("m-off-list", MetricThreadForm.M, 7.0, .9)]
    [Arguments("mj", MetricThreadForm.Mj, 10.0, 1.5)]
    [Arguments("mj-fine", MetricThreadForm.Mj, 6.0, .75)]
    [Arguments("mj-limit", MetricThreadForm.Mj, 10_000.0, 1.0)]
    public async Task Should_match_the_native_basic_diameters_and_external_root_radii(string key, MetricThreadForm form, double diameter, double pitch)
    {
        var dimensions = MetricThreadGeometry.GetBasicDimensions(form, diameter, pitch);
        var native = await Read(key);
        var measureNames = new[] { "diameter", "pitch", "pitch_diameter", "minor_internal", "minor_external" };
        await SplineSpaceTests.Match([dimensions.MajorDiameter, dimensions.Pitch, dimensions.PitchDiameter, dimensions.InternalMinorDiameter,
                dimensions.ExternalMinorDiameter],
            measureNames.Select(name => native.GetProperty(name).GetDouble()).ToArray(), key);

        var root = native.GetProperty("root_radius");
        await Assert.That(dimensions.ExternalRootRadii is null).IsEqualTo(root.ValueKind == JsonValueKind.Null);
        if (dimensions.ExternalRootRadii is { } radii)
        {
            await SplineSpaceTests.Match([radii.Minimum, radii.Maximum], [root[0].GetDouble(), root[1].GetDouble()], "MJ root radii");
            await Assert.That(radii.Minimum < radii.Maximum).IsTrue();
        }
    }

    [Test]
    [Arguments("m-minor-zero", MetricThreadForm.M, 1.226869, 1.0)]
    [Arguments("mj-minor-zero", MetricThreadForm.Mj, 1.154701, 1.0)]
    [Arguments("diameters-collapse", MetricThreadForm.M, 10.0, 1e-20)]
    public async Task Should_match_the_native_check_when_the_pitch_cannot_make_ordered_diameters(
        string key, MetricThreadForm form, double diameter, double pitch)
    {
        var native = await Read(key);
        await Assert.That(native.GetProperty("kind").GetString()).IsEqualTo("invalid");
        var failure = await Assert.That(() => MetricThreadGeometry.GetBasicDimensions(form, diameter, pitch)).Throws<ArgumentException>();
        await Assert.That(failure!.ParamName).IsEqualTo(nameof(pitch));
        await Assert.That(failure.Message.StartsWith(native.GetProperty("detail").GetString()!, StringComparison.Ordinal)).IsTrue();
    }

    [Test]
    [Arguments("zero", MetricThreadForm.M, 0.0, .2)]
    [Arguments("too-large", MetricThreadForm.Mj, 10_000.01, 1.0)]
    [Arguments("pitch-too-large", MetricThreadForm.Mj, 10_000.0, 10_000.01)]
    [Arguments("nonfinite", MetricThreadForm.M, 10.0, double.PositiveInfinity)]
    public async Task Should_match_the_native_refusal_of_a_size_outside_the_domain(string key, MetricThreadForm form, double diameter, double pitch)
    {
        var native = await Read(key);
        var failure = await Assert.That(() => MetricThreadGeometry.GetBasicDimensions(form, diameter, pitch)).Throws<ArgumentOutOfRangeException>();
        var majorFailed = native.GetProperty("parameter").GetString() == "diameter";
        await Assert.That(failure!.ParamName).IsEqualTo(majorFailed ? "majorDiameter" : nameof(pitch));
        var supplied = (double)failure.ActualValue!;
        await Assert.That(supplied).IsEqualTo(majorFailed ? diameter : pitch);
        if (native.GetProperty("kind").GetString() == "out_of_range")
            await Assert.That(supplied).IsEqualTo(native.GetProperty("value").GetDouble());
        else
            await Assert.That(double.IsFinite(supplied)).IsFalse();
    }

    private static async Task<JsonElement> Read(string key) => (await SolidCoreReference.ReadRecord(Fixture, Override, key)).Record;
}
