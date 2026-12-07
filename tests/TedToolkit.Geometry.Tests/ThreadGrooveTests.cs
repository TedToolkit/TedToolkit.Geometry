using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class ThreadGrooveTests
{
    private const string Fixture = "thread_grooves";
    private const string Override = "TEDTOOLKIT_THREAD_GROOVES_REFERENCE";

    [Test]
    [Arguments("v60", "Custom 10x1.5x60")]
    [Arguments("v90", "Custom 12x2x90")]
    [Arguments("tr", "Custom Tr20x2.5")]
    [Arguments("acme", "Custom Acme30x4")]
    [Arguments("metric-buttress", "Custom S21x2.5")]
    [Arguments("inch-buttress", "Custom Butt30x2.5")]
    [Arguments("square", "Custom Square12x2")]
    [Arguments("tiny", "Custom Square1.125x1")]
    public async Task Should_match_both_grooves_and_the_screw_sweep_sections(string key, string designation)
    {
        foreach (var (side, suffix, offset) in new[]
                 {
                     (ThreadSideRecord.External, "external", .02), (ThreadSideRecord.Internal, "internal", -.02),
                 })
        {
            var success = ThreadGrooveOperations.TryGetCustomGroove(designation, side, out var groove, out var refusal);
            await Assert.That(success).IsTrue().Because(refusal?.ToString() ?? key);
            var native = await Read($"{key}-{suffix}");
            var readBack = RoundTrip(groove);
            await Assert.That(ThreadGrooveConverter.ToRecord(ThreadGrooveConverter.ToKernel(readBack))).IsEqualTo(groove);
            await MatchObservation(readBack, groove.CrestRadius + offset, native);
        }
    }

    [Test]
    [Arguments(ThreadSideRecord.External, "external", .0625)]
    [Arguments(ThreadSideRecord.Internal, "internal", -.0625)]
    public async Task Should_match_signed_taper_and_the_free_end_gauge_offset(ThreadSideRecord side, string suffix, double taper)
    {
        await Assert.That(ThreadGrooveOperations.TryGetCustomGroove("Custom S21x2.5", side, out var parallel, out _)).IsTrue();
        var groove = RoundTrip(parallel with { TaperOnDiameter = taper, GaugeLength = 4.1, ThreadLength = 7.8 });
        await MatchObservation(groove, groove.CrestRadius, await Read("tapered-" + suffix));
    }

    [Test]
    [Arguments("too-fine-tr", "Custom Tr10x0.2")]
    [Arguments("too-fine-acme", "Custom Acme10x0.1")]
    [Arguments("invalid", "Custom 2x1x20")]
    public async Task Should_retain_the_native_refusal_on_the_portable_result(string key, string designation)
    {
        await Assert.That(ThreadGrooveOperations.TryGetCustomGroove(designation, ThreadSideRecord.External, out _, out var refusal)).IsFalse();
        var native = await Read(key);
        var readBack = RoundTrip(refusal!);
        await Assert.That(native.GetProperty("type").GetString()).IsEqualTo("invalid");
        await Assert.That(readBack.Kind).IsEqualTo(ThreadGrooveRefusalKindRecord.Invalid);
        await Assert.That(readBack.Detail).IsEqualTo(native.GetProperty("why").GetString());
    }

    [Test]
    public async Task Should_stop_the_internal_cut_halfway_to_the_axis_even_with_the_full_requested_reach()
    {
        await Assert.That(ThreadGrooveOperations.TryGetCustomGroove("Custom Square1.125x1", ThreadSideRecord.Internal, out var groove, out _)).IsTrue();
        await Assert.That(ThreadGrooveOperations.GetReach(groove)).IsEqualTo(.1);
        var section = ThreadGrooveOperations.CreateSection(groove, groove.CrestRadius - .02);
        await Assert.That(section.Corners[0].X).IsEqualTo((groove.CrestRadius - .02) / 2);
        await Assert.That(section.AxialWidth).IsEqualTo(groove.Pitch / 2);
    }

    private static async Task MatchObservation(ThreadGrooveRecord groove, double faceRadius, JsonElement native)
    {
        await MatchGroove(groove, native.GetProperty("groove"));
        var moved = ThreadGrooveOperations.WithMajorDiameter(groove, 2 * ThreadGrooveOperations.GetMajorRadius(groove) + .75);
        await MatchGroove(moved, native.GetProperty("at_major"));
        var radius = (groove.CrestRadius + groove.RootRadius) / 2;
        var extents = ThreadGrooveOperations.GetExtents(groove, radius);
        var nativeExtents = native.GetProperty("extents");
        await Match([ThreadGrooveOperations.GetWidth(groove, radius), ThreadGrooveOperations.GetWidth(groove, groove.RootRadius),
                ThreadGrooveOperations.GetMajorRadius(groove), ThreadGrooveOperations.GetStartMajorDiameter(groove),
                ThreadGrooveOperations.GetReach(groove), extents.Negative, extents.Positive],
            [.. Numbers(native, "width", "root_width", "major_radius", "start_major", "reach"), nativeExtents[0].GetDouble(), nativeExtents[1].GetDouble()],
            "widths, extents and reach");
        await MatchSection(RoundTrip(ThreadGrooveOperations.CreateSection(groove, faceRadius)), native.GetProperty("section"));
        await MatchSection(ThreadGrooveOperations.CreateSection(groove, groove.CrestRadius), native.GetProperty("section_at_crest"));
    }

    private static async Task MatchGroove(ThreadGrooveRecord groove, JsonElement native)
    {
        await Assert.That(groove.Side == ThreadSideRecord.Internal).IsEqualTo(native.GetProperty("internal").GetBoolean());
        await Match([groove.NegativeFlankRadians, groove.PositiveFlankRadians, groove.CrestRadius, groove.CrestFlatWidth, groove.RootRadius,
                groove.EngagementDepth, groove.Pitch],
            Numbers(native, "flank_lo", "flank_hi", "crest_r", "crest_flat", "root_r", "basic_depth", "pitch"), "groove data");
        await Assert.That(groove.TaperOnDiameter).IsEqualTo(OptionalNumber(native, "taper"));
        await Assert.That(groove.GaugeLength).IsEqualTo(OptionalNumber(native, "gauge_length"));
        await Assert.That(groove.ThreadLength).IsEqualTo(OptionalNumber(native, "thread_length"));
    }

    private static Task MatchSection(ThreadGrooveSectionRecord section, JsonElement native) =>
        Match([section.AxialWidth, .. section.Corners.SelectMany(point => new[] { point.X, point.Y })],
            [native[1].GetDouble(), .. native[0].EnumerateArray().SelectMany(point => new[] { point[0].GetDouble(), point[1].GetDouble() })],
            "directed cutting section");

    private static T RoundTrip<T>(T value) => JsonSerializer.Deserialize<T>(JsonSerializer.Serialize(value))!;
    private static double[] Numbers(JsonElement element, params string[] names) => names.Select(name => element.GetProperty(name).GetDouble()).ToArray();
    private static double? OptionalNumber(JsonElement element, string name) =>
        element.GetProperty(name) is { ValueKind: JsonValueKind.Number } value ? value.GetDouble() : null;
    private static Task Match(double[] actual, double[] expected, string description) => SplineSpaceTests.Match(actual, expected, description);
    private static async Task<JsonElement> Read(string key) => (await SolidCoreReference.ReadRecord(Fixture, Override, key)).Record;
}
