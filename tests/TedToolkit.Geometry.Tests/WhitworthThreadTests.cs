using System.Globalization;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class WhitworthThreadTests
{
    private const string Fixture = "whitworth_threads";
    private const string Override = "TEDTOOLKIT_WHITWORTH_THREADS_REFERENCE";

    [Test]
    [Arguments(WhitworthThreadSeries.Bsw, 36, 22)]
    [Arguments(WhitworthThreadSeries.Bsf, 30, 19)]
    [Arguments(WhitworthThreadSeries.Ba, 26, 0)]
    public async Task Should_match_every_british_size_and_its_basic_and_fit_dimensions(WhitworthThreadSeries series, int total, int handbook)
    {
        var rows = await Read(WhitworthThreadCatalogue.GetSymbol(series));
        var catalogue = WhitworthThreadCatalogue.GetSizes(series);
        await Assert.That(catalogue.Length).IsEqualTo(total);
        await Assert.That(catalogue.Length).IsEqualTo(rows.GetArrayLength());
        await Assert.That(catalogue.Count(size => size.IsInHandbook)).IsEqualTo(handbook);
        for (var i = 0; i < catalogue.Length; i++)
        {
            var size = catalogue[i];
            var row = rows[i];
            var note = size.ToString();
            await Assert.That(size.Series).IsEqualTo(series);
            await Assert.That(note).IsEqualTo(row.GetProperty("designation").GetString());
            await Assert.That(size.Nominal).IsEqualTo(row.GetProperty("nominal").GetString());
            await Assert.That(size.IsInHandbook).IsEqualTo(row.GetProperty("official").GetBoolean());
            await Assert.That(size.IsDiscouraged).IsEqualTo(row.GetProperty("discouraged").GetBoolean());
            await Assert.That(size.AvailableFits.Length * 2).IsEqualTo(row.GetProperty("classCount").GetInt32());
            await Assert.That((double?)size.ThirtySeconds).IsEqualTo(OptionalNumber(row.GetProperty("inchUnits")));
            await Assert.That((double?)size.BaNumber).IsEqualTo(OptionalNumber(row.GetProperty("ba")));
            await Assert.That(size.ThreadsPerInch).IsEqualTo(OptionalNumber(row.GetProperty("tpi")));
            await Assert.That(WhitworthThreadCatalogue.TryParseDesignation(note, out var parsed)).IsTrue();
            await Assert.That(parsed).IsEqualTo(size);
            await MatchBasic(size.GetBasicDimensions, row.GetProperty("basic"), note);
            await Assert.That(size.GetDefaultTapDrill()).IsEqualTo(row.GetProperty("defaultDrill").GetDouble()).Because(note);
            await MatchCrests(size.GetTruncatedCrests, row.GetProperty("crests"), note);
            await MatchLimits((fit, side) => size.GetClassLimits(fit, side, allowExtrapolation: true), row.GetProperty("limits"), note);

            if (size.BaNumber is { } number)
            {
                await Assert.That(WhitworthThreadGeometry.GetBaRulePitch(number)).IsEqualTo(row.GetProperty("rulePitch").GetDouble());
                var basic = size.GetBasicDimensions();
                await Assert.That(WhitworthThreadCatalogue.TryFindBa(basic.MajorDiameter, basic.Pitch, out var found)).IsTrue();
                await Assert.That(found).IsEqualTo(size);
            }
            else
            {
                var diameter = size.ThirtySeconds!.Value / 32.0;
                await Assert.That(WhitworthThreadCatalogue.TryFindInch(diameter, size.ThreadsPerInch!.Value, out var found)).IsTrue();
                await Assert.That(found.ThirtySeconds).IsEqualTo(size.ThirtySeconds);
                await Assert.That(found.ThreadsPerInch).IsEqualTo(size.ThreadsPerInch);
            }
            if (!size.IsInHandbook)
                await Assert.That(() => size.GetClassLimits(WhitworthThreadFit.Close, ThreadSide.External)).Throws<KeyNotFoundException>();
        }
    }

    [Test]
    [Arguments("spaced-bsw")]
    [Arguments("tpi-bsw")]
    [Arguments("inches-bsw")]
    [Arguments("quoted-bsf")]
    [Arguments("tie-low")]
    [Arguments("tie-high")]
    [Arguments("wrong-pitch")]
    [Arguments("ba-prefix")]
    [Arguments("ba-suffix")]
    [Arguments("ba-outside")]
    [Arguments("decimal-bsw")]
    [Arguments("dispensed-with")]
    public async Task Should_match_designation_lookup(string key)
    {
        var row = await Read(key);
        var expected = row.GetProperty("designation").GetString();
        var success = WhitworthThreadCatalogue.TryParseDesignation(row.GetProperty("input").GetString(), out var size);
        await Assert.That(success ? size.ToString() : null).IsEqualTo(expected);
    }

    [Test]
    [Arguments("numeric-table")]
    [Arguments("numeric-near-tie")]
    [Arguments("numeric-unlisted")]
    [Arguments("numeric-coarse")]
    [Arguments("numeric-tiny")]
    [Arguments("numeric-fine")]
    [Arguments("numeric-unquantized")]
    [Arguments("numeric-oversize")]
    public async Task Should_match_arbitrary_inch_threads_tabled_provenance_and_refusals(string key)
    {
        var row = await Read(key);
        var d = row.GetProperty("diameter").GetDouble();
        var tpi = row.GetProperty("tpi").GetDouble();
        await MatchBasic(() => WhitworthThreadGeometry.GetInchBasicDimensions(d, tpi), row.GetProperty("basic"), key);
        await MatchCrests(() => WhitworthThreadGeometry.GetTruncatedCrests(d, tpi), row.GetProperty("crests"), key);
        await MatchLimits((fit, side) => WhitworthThreadGeometry.GetInchClassLimits(d, tpi, fit, side), row.GetProperty("limits"), key);
    }

    [Test]
    [Arguments("groove-bsw-screw")]
    [Arguments("groove-bsw-nut")]
    [Arguments("groove-fit-close")]
    [Arguments("groove-fit-medium")]
    [Arguments("groove-fit-loose")]
    [Arguments("groove-untabled-fit")]
    [Arguments("groove-side-refusal")]
    [Arguments("groove-ba-small")]
    [Arguments("groove-ba-hole")]
    [Arguments("groove-ba-class")]
    public async Task Should_match_basic_and_fitted_british_cutters_and_portable_refusals(string key)
    {
        var row = await Read(key);
        var name = row.GetProperty("designation").GetString()!;
        var side = row.GetProperty("internal").GetBoolean() ? ThreadSideRecord.Internal : ThreadSideRecord.External;
        var nativeFit = row.GetProperty("class");
        WhitworthThreadFitRecord? fit = nativeFit.ValueKind == JsonValueKind.Null ? null :
            new(nativeFit.GetProperty("name").GetString()!, nativeFit.GetProperty("side").GetString() == "internal" ? ThreadSideRecord.Internal : ThreadSideRecord.External);
        var request = new WhitworthThreadGrooveRequestRecord(name, side, fit);
        var restored = JsonSerializer.Deserialize<WhitworthThreadGrooveRequestRecord>(JsonSerializer.Serialize(request));
        await Assert.That(restored).IsEqualTo(request);
        var success = ThreadGrooveOperations.TryGetWhitworthGroove(restored, out var groove, out var refusal);
        var result = row.GetProperty("result");
        if (result.TryGetProperty("refusal", out var nativeRefusal))
        {
            await Assert.That(success).IsFalse();
            await Assert.That(groove).IsEqualTo(default(ThreadGrooveRecord));
            await Assert.That(refusal!.Kind.ToString()).IsEqualTo(nativeRefusal.GetString());
            return;
        }
        await Assert.That(success).IsTrue().Because(refusal?.Detail ?? key);
        await Assert.That(groove.Side).IsEqualTo(side);
        await Assert.That(ThreadGrooveConverter.ToRecord(ThreadGrooveConverter.ToKernel(groove))).IsEqualTo(groove);
        var fields = result.GetProperty("groove");
        await SplineSpaceTests.Match(
            [groove.NegativeFlankRadians, groove.PositiveFlankRadians, groove.CrestRadius, groove.CrestFlatWidth, groove.RootRadius, groove.EngagementDepth, groove.Pitch],
            [fields.GetProperty("flank_lo").GetDouble(), fields.GetProperty("flank_hi").GetDouble(), fields.GetProperty("crest_r").GetDouble(),
                fields.GetProperty("crest_flat").GetDouble(), fields.GetProperty("root_r").GetDouble(), fields.GetProperty("basic_depth").GetDouble(), fields.GetProperty("pitch").GetDouble()], key);
        var section = ThreadGrooveOperations.CreateSection(groove, groove.CrestRadius);
        var corners = result.GetProperty("section");
        await Assert.That(section.Corners.Length).IsEqualTo(corners.GetArrayLength());
        for (var i = 0; i < section.Corners.Length; i++)
            await SplineSpaceTests.Match([section.Corners[i].X, section.Corners[i].Y], [corners[i][0].GetDouble(), corners[i][1].GetDouble()], $"{key} corner {i}");
        await Assert.That(section.AxialWidth).IsEqualTo(result.GetProperty("width").GetDouble()).Within(1e-12);
    }

    private static async Task MatchBasic(Func<WhitworthThreadBasicDimensions> evaluate, JsonElement native, string note)
    {
        if (!native.TryGetProperty("values", out var values))
        {
            await MatchRefusal(evaluate, native);
            return;
        }
        var b = evaluate();
        await MatchValues([b.MajorDiameter, b.Pitch, b.ThreadsPerInch, b.Depth, b.PitchDiameter, b.MinorDiameter], values, note);
        await Assert.That(b.ThreadsPerInch.HasValue ? "Inch" : "Millimetre").IsEqualTo(native.GetProperty("unit").GetString());
        var correction = native.GetProperty("kept");
        await Assert.That(b.PitchCorrection.HasValue).IsEqualTo(correction.ValueKind != JsonValueKind.Null);
        if (b.PitchCorrection is { } p)
        {
            await Assert.That(p.Number).IsEqualTo(correction[0].GetByte());
            await Assert.That(p.PublishedPitch).IsEqualTo(double.Parse(correction[2].GetString()!, CultureInfo.InvariantCulture));
            await Assert.That(p.RulePitch).IsEqualTo(double.Parse(correction[3].GetString()!, CultureInfo.InvariantCulture));
        }
    }

    private static async Task MatchCrests(Func<WhitworthTruncatedCrests> evaluate, JsonElement native, string note)
    {
        if (!native.TryGetProperty("values", out var values))
        {
            await MatchRefusal(evaluate, native);
            return;
        }
        var c = evaluate();
        await MatchValues([c.ScrewMajorMaximum, c.ScrewMajorTolerance, c.NutMinorMinimum, c.NutMinorTolerance, c.NutMinorMaximum], values, note);
        await Assert.That(c.Source.ToString()).IsEqualTo(native.GetProperty("source").GetString());
    }

    private static async Task MatchLimits(Func<WhitworthThreadFit, ThreadSide, WhitworthThreadClassLimits> evaluate, JsonElement cases, string note)
    {
        foreach (var fit in WhitworthThreadGeometry.Fits)
        foreach (var side in Enum.GetValues<ThreadSide>())
        {
            var native = cases[(int)fit * 2 + (int)side];
            if (!native.TryGetProperty("diameters", out var diameters))
            {
                await MatchRefusal(() => evaluate(fit, side), native);
                continue;
            }
            var actual = evaluate(fit, side);
            var d = actual.Diameters;
            await Assert.That(actual.Side == ThreadSide.Internal).IsEqualTo(native.GetProperty("side").GetBoolean());
            await Assert.That(WhitworthThreadGeometry.GetFitName(actual.Fit)).IsEqualTo(native.GetProperty("class").GetString());
            await Assert.That(actual.Allowance).IsEqualTo(OptionalNumber(native.GetProperty("allowance")));
            await Assert.That(actual.PitchTolerance).IsEqualTo(native.GetProperty("tolerance").GetDouble()).Because(note);
            await Assert.That(actual.Source.ToString()).IsEqualTo(native.GetProperty("source").GetString());
            await Assert.That(d.GetIssue()).IsEqualTo(ThreadSizeLimitIssue.None);
            await MatchValues([d.Major.Minimum, d.Major.Maximum, d.Pitch.Minimum, d.Pitch.Maximum, d.Minor.Minimum, d.Minor.Maximum], diameters, note);
            var misprint = native.GetProperty("misprint");
            await Assert.That(actual.Correction.HasValue).IsEqualTo(misprint.ValueKind != JsonValueKind.Null);
            if (actual.Correction is { } correction)
            {
                await Assert.That(correction.PrintedMaximumPitchDiameter).IsEqualTo(double.Parse(misprint[4].GetString()!, CultureInfo.InvariantCulture));
                await Assert.That(correction.CorrectedMaximumPitchDiameter).IsEqualTo(double.Parse(misprint[5].GetString()!, CultureInfo.InvariantCulture));
            }
        }
    }

    private static async Task MatchValues(double?[] actual, JsonElement expected, string note)
    {
        await Assert.That(actual.Length).IsEqualTo(expected.GetArrayLength());
        for (var i = 0; i < actual.Length; i++)
        {
            var number = OptionalNumber(expected[i]);
            await Assert.That(actual[i].HasValue).IsEqualTo(number.HasValue).Because($"{note}, value {i}");
            if (number is { } value)
                await Assert.That(actual[i].GetValueOrDefault()).IsEqualTo(value).Within(1e-12).Because($"{note}, value {i}");
        }
    }

    private static async Task MatchRefusal<T>(Func<T> evaluate, JsonElement native)
    {
        if (native.TryGetProperty("notFound", out _))
            await Assert.That(evaluate).Throws<KeyNotFoundException>();
        else if (native.TryGetProperty("range", out _))
            await Assert.That(evaluate).Throws<ArgumentOutOfRangeException>();
        else
        {
            await Assert.That(native.TryGetProperty("invalid", out _)).IsTrue();
            await Assert.That(evaluate).Throws<ArgumentException>();
        }
    }

    private static double? OptionalNumber(JsonElement item) => item.ValueKind == JsonValueKind.Null ? null : item.GetDouble();
    private static async Task<JsonElement> Read(string key) => (await SolidCoreReference.ReadRecord(Fixture, Override, key)).Record;
}
