using System.Text.Json;

namespace TedToolkit.Geometry.Tests;

internal sealed class CustomThreadTests
{
    private const string Fixture = "custom_threads";
    private const string Override = "TEDTOOLKIT_CUSTOM_THREADS_REFERENCE";

    [Test]
    [Arguments("v60", "Custom 10x1.5x60")]
    [Arguments("v20", "Custom 30x1x20")]
    [Arguments("v90", "Custom 12x2x90")]
    [Arguments("v47", "   CUSTOM8,0000000 × 0,75 X 47,500000 ")]
    [Arguments("tr15", "Custom Tr9x1.5")]
    [Arguments("tr175", "Custom Tr9x1.75")]
    [Arguments("tr5", "Custom Tr30x5")]
    [Arguments("tr55", "Custom Tr30x5.5")]
    [Arguments("tr12", "Custom Tr60x12")]
    [Arguments("tr13", "Custom tr 60x13")]
    [Arguments("acme-coarse", "Custom Acme30x4")]
    [Arguments("acme-exact", "Custom ACME30x2.54")]
    [Arguments("acme-fine", "Custom Acme12x2")]
    [Arguments("metric-buttress", "Custom S21x2.5")]
    [Arguments("inch-buttress", "custom butt30x2.5")]
    [Arguments("square", "Custom Square12x2")]
    [Arguments("limit", "Custom Square+10000x.5")]
    public async Task Should_match_the_native_dimensions_and_read_back_the_canonical_designation(string key, string text)
    {
        var success = CustomThread.TryParse(text, out var thread, out var refusal);
        await Assert.That(success).IsTrue().Because(refusal.ToString());
        var native = await Read(key);
        await MatchThread(thread!, native);

        var canonical = thread!.Designation;
        await Assert.That(CustomThread.TryParse(canonical, out var readBack, out _)).IsTrue();
        await Assert.That(readBack!.Profile).IsEqualTo(thread.Profile);
        await Assert.That(readBack.Dimensions).IsEqualTo(thread.Dimensions);
        await Assert.That(CustomThread.TryParseProfile(" " + thread.ProfileToken.ToLowerInvariant(), out var profile, out _)).IsTrue();
        await Assert.That(profile).IsEqualTo(thread.Profile);

        var dimensions = thread.Dimensions;
        await Assert.That(dimensions.ExternalRootDiameter > 0 && dimensions.InternalMinorDiameter > 0).IsTrue();
        await Assert.That(dimensions.PitchDiameter < dimensions.MajorDiameter && dimensions.PitchDiameter > dimensions.InternalMinorDiameter
            && dimensions.PitchDiameter > dimensions.ExternalRootDiameter).IsTrue();
    }

    [Test]
    public async Task Should_match_binary_input_rounding_and_unrounded_dimensional_queries()
    {
        var profile = new CustomThreadProfile(CustomThreadForm.V, 47.1234565);
        await Assert.That(CustomThread.TryCreate(profile, 12.1234565, 1.1234565, out var thread, out _)).IsTrue();
        await MatchThread(thread!, await Read("rounded"));
        await Assert.That(CustomThread.TryGetBasicDimensions(profile, 12.123456789, 1.123456789, out var raw, out _)).IsTrue();
        await MatchDimensions(raw, await Read("raw-basic"));
        await Assert.That(raw.MajorDiameter).IsEqualTo(12.123456789);
        await Assert.That(raw.Pitch).IsEqualTo(1.123456789);
    }

    [Test]
    [Arguments("unrecognized", "Tr20x2.5")]
    [Arguments("unknown-symbol", "Custom Xx20x2.5")]
    [Arguments("old-v-spelling", "Custom V60 10x1.5")]
    [Arguments("angle-range", "Custom 10x1.5x90.000001")]
    [Arguments("angle-precision", "Custom 10x1.5x60.0000001")]
    [Arguments("invalid-number", "Custom Tr1e1x1")]
    [Arguments("pitch-precision", "Custom Square10x0.1234567")]
    [Arguments("range-major", "Custom Square10000.000001x1")]
    [Arguments("range-pitch", "Custom Square10x11")]
    [Arguments("negative-pitch", "Custom Square10x-1")]
    [Arguments("zero-pitch", "Custom Square10x0")]
    [Arguments("no minor", "Custom S4x3")]
    [Arguments("too-coarse", "Custom 2x1x20")]
    public async Task Should_match_a_refused_designation(string key, string text)
    {
        await Assert.That(CustomThread.TryParse(text, out var thread, out var refusal)).IsFalse();
        await Assert.That(thread is null).IsTrue();
        await MatchRefusal(refusal, await Read(key));
    }

    [Test]
    public async Task Should_match_length_precision_and_nonfinite_input_refusals()
    {
        var square = new CustomThreadProfile(CustomThreadForm.Square);
        await Assert.That(CustomThread.TryCreate(square, 10, double.PositiveInfinity, out _, out var nonfinite)).IsFalse();
        await MatchRefusal(nonfinite, await Read("nonfinite-size"));
        await Assert.That(CustomThread.TryCreate(new(CustomThreadForm.V, double.NaN), 10, 1, out _, out var badAngle)).IsFalse();
        await MatchRefusal(badAngle, await Read("nonfinite-angle"));
        await Assert.That(CustomThread.TryCreate(square, 10, 1e-8, out _, out var roundedZero)).IsFalse();
        await MatchRefusal(roundedZero, await Read("pitch-rounds-to-zero"));
        await Assert.That(CustomThread.TryGetBasicDimensions(square, 10, 1e-17, out _, out var pitchTooFine)).IsFalse();
        await MatchRefusal(pitchTooFine, await Read("raw-too-fine"));
        await Assert.That(CustomThread.TryParse(new string(' ', 64) + "Custom Square12x2", out _, out var tooLong)).IsFalse();
        await MatchRefusal(tooLong, await Read("too-long"));
    }

    private static async Task MatchThread(CustomThread thread, JsonElement native)
    {
        await Assert.That(thread.Designation).IsEqualTo(native.GetProperty("designation").GetString());
        await Assert.That(thread.ProfileToken).IsEqualTo(native.GetProperty("token").GetString());
        var flanks = native.GetProperty("flanks");
        await Assert.That(thread.FlankAnglesDegrees is null).IsEqualTo(flanks.ValueKind == JsonValueKind.Null);
        if (thread.FlankAnglesDegrees is { } angle)
            await SplineSpaceTests.Match([angle.Pressure, angle.Clearance], [flanks[0].GetDouble(), flanks[1].GetDouble()], "flank angles");
        await MatchDimensions(thread.Dimensions, native.GetProperty("basic"));
    }

    private static async Task MatchDimensions(CustomThreadDimensions dimensions, JsonElement native)
    {
        var names = new[] { "major", "pitch", "pitch_diameter", "minor_external", "minor_internal", "major_internal", "thread_height" };
        await SplineSpaceTests.Match(
            [dimensions.MajorDiameter, dimensions.Pitch, dimensions.PitchDiameter, dimensions.ExternalRootDiameter, dimensions.InternalMinorDiameter,
                dimensions.InternalRootDiameter, dimensions.ExternalThreadHeight],
            names.Select(name => native.GetProperty(name).GetDouble()).ToArray(), "basic diameters");
        await Assert.That(dimensions.CrestClearance).IsEqualTo(GetNumber(native, "crest_clearance"));
    }

    private static async Task MatchRefusal(CustomThreadRefusal refusal, JsonElement native)
    {
        await Assert.That(refusal.Kind.ToString()).IsEqualTo(native.GetProperty("kind").GetString());
        var parameter = GetText(native, "parameter") switch
        {
            "diameter" => "majorDiameterMillimetres",
            "pitch" => "pitchMillimetres",
            "included angle" => "includedAngleDegrees",
            _ => null,
        };
        await Assert.That(refusal.ParameterName).IsEqualTo(parameter);
        await Assert.That(refusal.Detail).IsEqualTo(GetText(native, "detail"));
        await Assert.That(refusal.Value).IsEqualTo(GetNumber(native, "value"));
        await Assert.That(refusal.ExclusiveMinimum).IsEqualTo(GetNumber(native, "above"));
        await Assert.That(refusal.InclusiveMaximum).IsEqualTo(GetNumber(native, "up_to"));
    }

    private static async Task<JsonElement> Read(string key) => (await SolidCoreReference.ReadRecord(Fixture, Override, key)).Record;
    private static double? GetNumber(JsonElement item, string name) =>
        item.TryGetProperty(name, out var property) && property.ValueKind == JsonValueKind.Number ? property.GetDouble() : null;
    private static string? GetText(JsonElement item, string name) =>
        item.TryGetProperty(name, out var property) ? property.GetString() : null;
}
