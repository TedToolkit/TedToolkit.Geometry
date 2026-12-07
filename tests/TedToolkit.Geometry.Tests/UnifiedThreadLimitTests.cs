using System.Globalization;
using System.Text.Json;

namespace TedToolkit.Geometry.Tests;

internal sealed class UnifiedThreadLimitTests
{
    private const string Fixture = "unified_thread_limits";
    private const string Override = "TEDTOOLKIT_UNIFIED_THREAD_LIMITS_REFERENCE";

    [Test]
    [Arguments(UnifiedThreadSeries.Unc)]
    [Arguments(UnifiedThreadSeries.Unf)]
    [Arguments(UnifiedThreadSeries.Unef)]
    [Arguments(UnifiedThreadSeries.Un4)]
    [Arguments(UnifiedThreadSeries.Un6)]
    [Arguments(UnifiedThreadSeries.Un8)]
    [Arguments(UnifiedThreadSeries.Un12)]
    [Arguments(UnifiedThreadSeries.Un16)]
    [Arguments(UnifiedThreadSeries.Un20)]
    [Arguments(UnifiedThreadSeries.Un28)]
    [Arguments(UnifiedThreadSeries.Un32)]
    [Arguments(UnifiedThreadSeries.Uns)]
    public async Task Should_match_every_listed_class_limit_and_its_source(UnifiedThreadSeries series)
    {
        var native = await Read(UnifiedThreadCatalogue.GetSeriesName(series));
        var sizes = UnifiedThreadCatalogue.GetSizes(series);
        await Assert.That(sizes.Length).IsEqualTo(native.GetArrayLength());
        for (var i = 0; i < sizes.Length; i++)
        {
            var size = sizes[i];
            var row = native[i];
            var designation = size.ToString();
            var diameter = size.Nominal.Inches;
            var tpi = size.Tpi.Value;
            await Assert.That(designation).IsEqualTo(row.GetProperty("designation").GetString());
            await MatchTolerance(diameter, tpi, series, row.GetProperty("tolerance_2a"), designation);
            await MatchEngagement(UnifiedThreadGeometry.GetEngagement(diameter, tpi, series), row.GetProperty("engagement"), designation);
            var nativeClasses = row.GetProperty("classes");
            var classes = size.GetAvailableClasses();
            await Assert.That(classes.Length).IsEqualTo(nativeClasses.GetArrayLength());
            for (var j = 0; j < classes.Length; j++)
                await MatchLimits(size.GetClassLimits(classes[j]), nativeClasses[j], $"{designation} {classes[j]}");
        }
    }

    [Test]
    [Arguments("special-fits")]
    [Arguments("custom-nominal")]
    [Arguments("two-tenths-not-table")]
    [Arguments("just-in-row")]
    [Arguments("just-out-of-row")]
    [Arguments("round-allowance-even")]
    [Arguments("round-pitch-tolerance-even")]
    [Arguments("derived-pitch-tolerance")]
    [Arguments("known-omission")]
    [Arguments("given-external")]
    [Arguments("given-internal")]
    [Arguments("misprint-pitch")]
    [Arguments("misprint-matching-across-series")]
    [Arguments("three-place-below")]
    [Arguments("three-place-tolerance")]
    [Arguments("minor-formula-at-13")]
    [Arguments("minor-formula-below-13")]
    [Arguments("minor-formula-at-4")]
    [Arguments("minor-formula-below-4")]
    [Arguments("retained-allowance-is-too-large")]
    [Arguments("rounded-minors-cross")]
    [Arguments("rounded-diameter-bands-cross")]
    [Arguments("coarse-basic-profile")]
    [Arguments("engagement-zero")]
    [Arguments("engagement-infinite")]
    [Arguments("engagement-largest")]
    [Arguments("engagement-denormal")]
    [Arguments("engagement-too-large")]
    [Arguments("diameter-largest")]
    [Arguments("diameter-infinite")]
    [Arguments("tpi-infinite")]
    public async Task Should_match_native_formula_options_printed_exceptions_and_refusals(string key)
    {
        var native = await Read(key);
        await Assert.That(UnifiedThreadCatalogue.TryParseSeries(native.GetProperty("series").GetString(), out var series)).IsTrue();
        await Assert.That(UnifiedThreadClasses.TryParse(native.GetProperty("class").GetString(), out var toleranceClass)).IsTrue();
        var diameter = ReadDoubleBits(native.GetProperty("diameter"));
        var tpi = ReadDoubleBits(native.GetProperty("tpi"));
        var nativeLength = native.GetProperty("length");
        double? length = nativeLength.ValueKind == JsonValueKind.Null ? null : ReadDoubleBits(nativeLength);
        var mode = native.GetProperty("as_printed").GetBoolean() ? UnifiedThreadLimitMode.Handbook : UnifiedThreadLimitMode.Construction;
        UnifiedThreadClassLimits Evaluate() => UnifiedThreadGeometry.GetClassLimits(diameter, tpi, series, toleranceClass, length, mode);

        var expected = native.GetProperty("result");
        if (expected.TryGetProperty("range", out var range))
        {
            var error = await Assert.That(Evaluate).Throws<ArgumentOutOfRangeException>();
            var parameter = range.GetString() switch
            {
                "diameter" => "majorDiameter",
                "threads per inch" => "threadsPerInch",
                "length of engagement" => "engagementLength",
                _ => throw new InvalidDataException("Unrecognized Rust range failure."),
            };
            await Assert.That(error!.ParamName).IsEqualTo(parameter);
            return;
        }
        if (expected.TryGetProperty("invalid", out var invalid))
        {
            var error = await Assert.That(Evaluate).Throws<ArgumentException>();
            await Assert.That(error!.ParamName).IsEqualTo("threadsPerInch");
            var reason = invalid.GetString()!;
            var detail = reason.Contains("too coarse", StringComparison.Ordinal) ? "too coarse" :
                reason.Contains("would cross", StringComparison.Ordinal) ? "would cross" : "rounded Unified thread limits";
            await Assert.That(error.Message).Contains(detail);
            return;
        }
        await MatchLimits(Evaluate(), expected, key);
    }

    [Test]
    public async Task Should_match_each_engagement_band_at_and_around_its_boundaries()
    {
        foreach (var row in (await Read("engagement-bands")).EnumerateArray())
        {
            var diameter = ReadDoubleBits(row[0]);
            var tpi = ReadDoubleBits(row[1]);
            var note = $"{diameter:R} inches at {tpi:R} TPI";
            await MatchEngagement(UnifiedThreadGeometry.GetEngagement(diameter, tpi, UnifiedThreadSeries.Uns), row[2], note);
            await MatchTolerance(diameter, tpi, UnifiedThreadSeries.Uns, row[3], note);
        }
    }

    private static async Task MatchTolerance(double diameter, double tpi, UnifiedThreadSeries series, JsonElement native, string note) =>
        await Assert.That(UnifiedThreadGeometry.GetClass2APitchTolerance(diameter, tpi, series))
            .IsEqualTo(decimal.Parse(native.GetString()!, CultureInfo.InvariantCulture)).Because(note);

    private static async Task MatchLimits(UnifiedThreadClassLimits result, JsonElement native, string note)
    {
        await Assert.That(UnifiedThreadClasses.GetName(result.ToleranceClass)).IsEqualTo(native.GetProperty("class").GetString()).Because(note);
        await Assert.That(result.Side.ToString()).IsEqualTo(native.GetProperty("side").GetString()).Because(note);
        await Assert.That(result.IsHandbookRow).IsEqualTo(native.GetProperty("handbook").GetBoolean()).Because(note);
        await Assert.That(result.Limits.GetIssue()).IsEqualTo(ThreadSizeLimitIssue.None).Because(note);
        double?[] actual =
        [
            result.Allowance, result.PitchTolerance, result.Limits.Major.Minimum, result.Limits.Major.Maximum,
            result.Limits.Pitch.Minimum, result.Limits.Pitch.Maximum, result.Limits.Minor.Minimum, result.Limits.Minor.Maximum,
            result.MinorMinimumAtFourPlaces, result.MinorMaximumAtFourPlaces,
        ];
        var nativeValues = native.GetProperty("values");
        for (var i = 0; i < actual.Length; i++)
        {
            var value = nativeValues[i];
            await Assert.That(actual[i]).IsEqualTo(value.ValueKind == JsonValueKind.Null ? null : value.GetDouble()).Because($"{note}, quantity {i}");
        }

        await MatchEngagement(result.Engagement, native.GetProperty("engagement"), note);
        var changes = native.GetProperty("adjustments");
        await Assert.That(result.AdjustedLimits.Length).IsEqualTo(changes.GetArrayLength()).Because(note);
        for (var i = 0; i < result.AdjustedLimits.Length; i++)
        {
            var actualChange = result.AdjustedLimits[i];
            var expectedChange = changes[i];
            await Assert.That(actualChange.Quantity).IsEqualTo(ReadQuantity(expectedChange[0])).Because(note);
            await Assert.That(actualChange.Value).IsEqualTo(expectedChange[1].GetDouble()).Because(note);
            await Assert.That(actualChange.Construction).IsEqualTo(expectedChange[2].GetDouble()).Because(note);
            await Assert.That(actualChange.IsPrintedValue).IsEqualTo(expectedChange[3].GetBoolean()).Because(note);
        }

        var nativeMisprint = native.GetProperty("misprint");
        await Assert.That(result.Misprint.HasValue).IsEqualTo(nativeMisprint.ValueKind != JsonValueKind.Null).Because(note);
        if (result.Misprint is { } misprint)
        {
            await Assert.That(misprint.Size.TenThousandths).IsEqualTo(nativeMisprint[0].GetUInt32()).Because(note);
            await Assert.That(misprint.Tpi.Value).IsEqualTo(nativeMisprint[1].GetDouble()).Because(note);
            await Assert.That(UnifiedThreadCatalogue.GetSeriesName(misprint.Series)).IsEqualTo(nativeMisprint[2].GetString()).Because(note);
            await Assert.That(UnifiedThreadClasses.GetName(misprint.ToleranceClass)).IsEqualTo(nativeMisprint[3].GetString()).Because(note);
            await Assert.That(misprint.Quantity).IsEqualTo(ReadQuantity(nativeMisprint[4])).Because(note);
            await Assert.That(misprint.PrintedValue).IsEqualTo(decimal.Parse(nativeMisprint[5].GetString()!, CultureInfo.InvariantCulture)).Because(note);
            await Assert.That(misprint.Source.Length > 0).IsTrue();
        }
    }

    private static async Task MatchEngagement(UnifiedThreadEngagement engagement, JsonElement native, string note)
    {
        var kind = native[0].GetString() switch
        {
            "one" => UnifiedThreadEngagementKind.OneDiameter,
            "nine" => UnifiedThreadEngagementKind.NinePitches,
            "given" => UnifiedThreadEngagementKind.Given,
            _ => throw new InvalidDataException("Unrecognized Rust engagement rule."),
        };
        await Assert.That(engagement.Kind).IsEqualTo(kind).Because(note);
        await Assert.That(engagement.Length).IsEqualTo(ReadDoubleBits(native[1])).Because(note);
        await Assert.That(engagement.BasisDiameter).IsEqualTo(ReadDoubleBits(native[2])).Because(note);
    }

    private static double ReadDoubleBits(JsonElement value) =>
        BitConverter.UInt64BitsToDouble(ulong.Parse(value.GetString()!, NumberStyles.AllowHexSpecifier, CultureInfo.InvariantCulture));

    private static UnifiedThreadQuantity ReadQuantity(JsonElement value) => value.GetString() switch
    {
        "allowance" => UnifiedThreadQuantity.Allowance,
        "major_max" => UnifiedThreadQuantity.MajorMaximum,
        "major_min" => UnifiedThreadQuantity.MajorMinimum,
        "pitch_max" => UnifiedThreadQuantity.PitchMaximum,
        "pitch_min" => UnifiedThreadQuantity.PitchMinimum,
        "pitch_tolerance" => UnifiedThreadQuantity.PitchTolerance,
        "minor_max" => UnifiedThreadQuantity.MinorMaximum,
        "minor_min" => UnifiedThreadQuantity.MinorMinimum,
        _ => throw new InvalidDataException("Unexpected Rust thread limit quantity."),
    };

    private static async Task<JsonElement> Read(string key) => (await SolidCoreReference.ReadRecord(Fixture, Override, key)).Record;
}
