using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class AmericanTaperPipeThreadTests
{
    private const string Fixture = "american_taper_pipe_threads";
    private const string Override = "TEDTOOLKIT_AMERICAN_TAPER_PIPE_THREADS_REFERENCE";

    [Test]
    [Arguments(AmericanPipeThreadSeries.Npt, 24)]
    [Arguments(AmericanPipeThreadSeries.Nptf, 12)]
    public async Task Should_match_the_full_taper_catalogues_and_gauge_conditions(AmericanPipeThreadSeries series, int count)
    {
        var rows = await Read(AmericanPipeThreadCatalogue.GetSymbol(series));
        var threads = AmericanPipeThreadCatalogue.GetSizes(series);
        await Assert.That(threads.Length).IsEqualTo(count);
        await Assert.That(threads.Length).IsEqualTo(rows.GetArrayLength());
        for (var i = 0; i < threads.Length; i++)
        {
            var size = threads[i];
            var native = rows[i];
            var designation = size.ToString();
            await Assert.That(designation).IsEqualTo(native.GetProperty("name").GetString());
            await Assert.That(size.NominalSize.Sixteenths).IsEqualTo(native.GetProperty("size").GetUInt32());
            await Assert.That(AmericanPipeThreadCatalogue.TryFind(series, size.NominalSize, out var bySize)).IsTrue();
            await Assert.That(bySize).IsEqualTo(size);
            await Assert.That(AmericanPipeThreadCatalogue.TryParseDesignation(designation, out var parsed)).IsTrue();
            await Assert.That(parsed).IsEqualTo(size);
            await MatchBasic(size.GetBasicDimensions, native.GetProperty("basic"), designation);
            foreach (var side in Enum.GetValues<ThreadSide>())
            {
                var gauge = size.GetGauge(side);
                var expected = native.GetProperty("gauges")[(int)side];
                await Assert.That(gauge.Side == ThreadSide.Internal).IsEqualTo(expected.GetProperty("internal").GetBoolean());
                await Assert.That(gauge.Plane.ToString()).IsEqualTo(expected.GetProperty("plane").GetString());
                await Assert.That(gauge.ToleranceTurns).IsEqualTo(expected.GetProperty("turns").GetByte());
                await Assert.That(gauge.BasicTaperInchesPerFoot).IsEqualTo(expected.GetProperty("taper").GetDouble());
                await SplineSpaceTests.Match([gauge.BasicPitchDiameter, gauge.EquivalentPitchDiameter.Minimum, gauge.EquivalentPitchDiameter.Maximum],
                    Numbers(expected.GetProperty("diameters")), designation);
                await MatchForm(() => gauge.Form, expected.GetProperty("form"), designation);
            }
        }
    }

    [Test]
    [Arguments(16U)]
    [Arguments(23U)]
    [Arguments(28U)]
    [Arguments(36U)]
    [Arguments(54U)]
    [Arguments(32U)]
    [Arguments(0U)]
    public async Task Should_match_taper_form_tables_for_each_pitch_and_refuse_missing_pitches(uint halves)
    {
        var native = await Read($"form-{halves}");
        await MatchForm(() => AmericanPipeThreadGeometry.GetFormLimits(AmericanPipeThreadSeries.Npt, halves), native.GetProperty("npt"), $"NPT {halves}/2 tpi");
        await MatchForm(() => AmericanPipeThreadGeometry.GetFormLimits(AmericanPipeThreadSeries.Nptf, halves), native.GetProperty("nptf"), $"NPTF {halves}/2 tpi");
    }

    [Test]
    [Arguments("half-pitch")]
    [Arguments("half-pitch-hyphen")]
    [Arguments("half-pitch-decimal")]
    [Arguments("joined-series")]
    [Arguments("no-pitch")]
    [Arguments("dryseal")]
    [Arguments("wrong-pitch")]
    [Arguments("wrong-case")]
    [Arguments("excluded-nptf")]
    [Arguments("unreduced")]
    public async Task Should_match_the_handbook_designation_spellings(string key)
    {
        var native = await Read(key);
        var found = AmericanPipeThreadCatalogue.TryParseDesignation(native.GetProperty("designation").GetString(), out var size);
        await Assert.That(found ? size.ToString() : null).IsEqualTo(native.GetProperty("result").GetString());
    }

    [Test]
    [Arguments("custom")]
    [Arguments("custom-tie")]
    [Arguments("fine-tpi")]
    [Arguments("coarse")]
    [Arguments("zero-length")]
    [Arguments("negative-diameter")]
    public async Task Should_match_continuous_taper_geometry_and_refusals(string key)
    {
        var native = await Read(key);
        var input = Numbers(native.GetProperty("input"));
        await MatchBasic(() => AmericanPipeThreadGeometry.GetTaperBasicDimensions(input[0], input[1], input[2]), native.GetProperty("result"), key);
    }

    [Test]
    [Arguments(0U)]
    [Arguments(1U)]
    [Arguments(2U)]
    [Arguments(4U)]
    [Arguments(48U)]
    [Arguments(192U)]
    [Arguments(193U)]
    public async Task Should_match_the_shared_basic_size_lookup(uint units) => await MatchBasic(
        () => AmericanPipeThreadGeometry.GetNptBasicDimensions(new(units)), await Read($"nominal-{units}"), $"nominal {units}/16");

    [Test]
    [Arguments("screw-npt")]
    [Arguments("hole-npt")]
    [Arguments("screw-nptf")]
    [Arguments("hole-nptf")]
    [Arguments("half-tpi-npt")]
    [Arguments("class-npt")]
    [Arguments("class-nptf")]
    public async Task Should_match_portable_taper_cutters_and_class_refusal(string key) => await MatchPortableGroove(await Read(key), key);

    internal static async Task MatchPortableGroove(JsonElement native, string key)
    {
        var classJson = native.GetProperty("class");
        var requestedClass = classJson.ValueKind == JsonValueKind.Null ? null : classJson.GetProperty("name").GetString();
        var side = native.GetProperty("internal").GetBoolean() ? ThreadSideRecord.Internal : ThreadSideRecord.External;
        var request = new AmericanPipeThreadGrooveRequestRecord(native.GetProperty("designation").GetString()!, side, requestedClass);
        var restored = JsonSerializer.Deserialize<AmericanPipeThreadGrooveRequestRecord>(JsonSerializer.Serialize(request));
        await Assert.That(restored).IsEqualTo(request);
        var success = ThreadGrooveOperations.TryGetAmericanPipeGroove(restored, out var groove, out var refusal);
        var result = native.GetProperty("result");
        if (result.TryGetProperty("refusal", out var reason))
        {
            await Assert.That(success).IsFalse();
            await Assert.That(groove).IsEqualTo(default(ThreadGrooveRecord));
            await Assert.That(refusal!.Kind.ToString()).IsEqualTo(reason.GetString());
            return;
        }
        await Assert.That(success).IsTrue().Because(refusal?.Detail ?? key);
        await Assert.That(groove.Side).IsEqualTo(side);
        await Assert.That(ThreadGrooveConverter.ToRecord(ThreadGrooveConverter.ToKernel(groove))).IsEqualTo(groove);
        var g = result.GetProperty("groove");
        await SplineSpaceTests.Match([groove.NegativeFlankRadians, groove.PositiveFlankRadians, groove.CrestRadius,
            groove.CrestFlatWidth, groove.RootRadius, groove.EngagementDepth, groove.Pitch],
            [g.GetProperty("flank_lo").GetDouble(), g.GetProperty("flank_hi").GetDouble(), g.GetProperty("crest_r").GetDouble(),
                g.GetProperty("crest_flat").GetDouble(), g.GetProperty("root_r").GetDouble(), g.GetProperty("basic_depth").GetDouble(),
                g.GetProperty("pitch").GetDouble()], key);
        await Assert.That(groove.TaperOnDiameter).IsEqualTo(OptionalNumber(g.GetProperty("taper")));
        await Assert.That(groove.GaugeLength).IsEqualTo(OptionalNumber(g.GetProperty("gauge_length")));
        await Assert.That(groove.ThreadLength).IsEqualTo(OptionalNumber(g.GetProperty("thread_length")));
        var section = ThreadGrooveOperations.CreateSection(groove, groove.CrestRadius);
        var corners = result.GetProperty("section");
        await Assert.That(section.Corners.Length).IsEqualTo(corners.GetArrayLength());
        for (var i = 0; i < section.Corners.Length; i++)
            await SplineSpaceTests.Match([section.Corners[i].X, section.Corners[i].Y], Numbers(corners[i]), $"{key} corner {i}");
        await Assert.That(section.AxialWidth).IsEqualTo(result.GetProperty("width").GetDouble()).Within(1e-12);
    }

    private static async Task MatchBasic(Func<AmericanPipeThreadBasicDimensions> evaluate, JsonElement native, string note)
    {
        if (!native.TryGetProperty("values", out var values))
        {
            await MatchRefusal(evaluate, native);
            return;
        }
        var b = evaluate();
        await SplineSpaceTests.Match([b.OutsideDiameter, b.ThreadsPerInch, b.HandTightEngagement, b.PitchDiameterAtSmallEnd, b.PitchDiameterAtGauge,
            b.PitchDiameterAtEffectiveEnd, b.EffectiveThreadLength, b.ThreadHeight], Numbers(values), note);
        await SplineSpaceTests.Match([b.UnroundedPitchDiameterAtSmallEnd, b.UnroundedPitchDiameterAtGauge,
            b.UnroundedPitchDiameterAtEffectiveEnd, b.UnroundedEffectiveThreadLength], Numbers(native.GetProperty("unrounded")), $"{note} unrounded");
    }

    private static async Task MatchForm(Func<AmericanPipeThreadFormLimits> evaluate, JsonElement native, string note)
    {
        if (!native.TryGetProperty("values", out var values))
        {
            await MatchRefusal(evaluate, native);
            return;
        }
        var f = evaluate();
        await SplineSpaceTests.Match([f.TaperInchesPerFoot.Minimum, f.TaperInchesPerFoot.Maximum, f.ThreadHeight.Minimum, f.ThreadHeight.Maximum,
            f.CrestTruncation.Minimum, f.CrestTruncation.Maximum, f.RootTruncation.Minimum, f.RootTruncation.Maximum, f.CrestFlat.Minimum,
            f.CrestFlat.Maximum, f.RootFlat.Minimum, f.RootFlat.Maximum, f.LeadTolerance, f.AngleToleranceDegrees], Numbers(values), note);
        await Assert.That(f.AngleReference.ToString()).IsEqualTo(native.GetProperty("angle").GetString());
        var kept = native.GetProperty("kept");
        await Assert.That(f.PredictedMaximumHeight.HasValue).IsEqualTo(kept.ValueKind != JsonValueKind.Null);
        if (f.PredictedMaximumHeight is { } prediction)
        {
            await Assert.That(f.ThreadHeight.Maximum).IsEqualTo(kept[0].GetDouble());
            await Assert.That(prediction).IsEqualTo(kept[1].GetDouble());
        }
    }

    private static async Task MatchRefusal<T>(Func<T> evaluate, JsonElement native)
    {
        if (native.TryGetProperty("notFound", out _))
            await Assert.That(evaluate).Throws<KeyNotFoundException>();
        else if (native.TryGetProperty("range", out _))
            await Assert.That(evaluate).Throws<ArgumentOutOfRangeException>();
        else if (native.TryGetProperty("arithmetic", out _))
            await Assert.That(evaluate).Throws<ArithmeticException>();
        else
        {
            await Assert.That(native.TryGetProperty("invalid", out _)).IsTrue();
            await Assert.That(evaluate).Throws<ArgumentException>();
        }
    }

    private static double[] Numbers(JsonElement element) => element.EnumerateArray().Select(value => value.GetDouble()).ToArray();
    private static double? OptionalNumber(JsonElement element) => element.ValueKind == JsonValueKind.Null ? null : element.GetDouble();
    private static async Task<JsonElement> Read(string key) => (await SolidCoreReference.ReadRecord(Fixture, Override, key)).Record;
}
