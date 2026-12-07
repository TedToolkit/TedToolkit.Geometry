using System.Globalization;
using System.Text.Json;

namespace TedToolkit.Geometry.Tests;

internal sealed class UnifiedTapDrillTests
{
    private const string Fixture = "unified_tap_drills";
    private const string Override = "TEDTOOLKIT_UNIFIED_TAP_DRILLS_REFERENCE";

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
    public async Task Should_match_all_published_drill_rows_default_selection_and_ranges(UnifiedThreadSeries series)
    {
        var records = await Read(UnifiedThreadCatalogue.GetSeriesName(series));
        var sizes = UnifiedThreadCatalogue.GetSizes(series);
        await Assert.That(records.GetArrayLength()).IsEqualTo(sizes.Length);
        UnifiedThreadClass[] internalClasses = [UnifiedThreadClass.B1, UnifiedThreadClass.B2, UnifiedThreadClass.B3];
        for (var i = 0; i < sizes.Length; i++)
        {
            var size = sizes[i];
            var native = records[i];
            var label = size.ToString();
            await Assert.That(label).IsEqualTo(native.GetProperty("designation").GetString());

            var expectedDrills = native.GetProperty("drills");
            var drills = UnifiedThreadTapDrills.GetDrills(size);
            await Assert.That(drills.Length).IsEqualTo(expectedDrills.GetArrayLength()).Because(label);
            for (var j = 0; j < drills.Length; j++)
                await MatchDrill(drills[j], expectedDrills[j], label);

            var diameter = size.Nominal.Inches;
            var tpi = size.Tpi.Value;
            var selection = UnifiedThreadTapDrills.GetDefaultDrill(diameter, tpi, series);
            var expectedSelection = native.GetProperty("default");
            await Assert.That(selection.DiameterMillimetres).IsEqualTo(expectedSelection[0].GetDouble()).Because(label);
            await Assert.That(selection.PublishedDrill is null).IsEqualTo(expectedSelection[1].ValueKind == JsonValueKind.Null).Because(label);
            if (selection.PublishedDrill is { } selected)
                await MatchDrill(selected, expectedDrills[expectedSelection[1].GetInt32()], label);

            await MatchRange(() => UnifiedThreadTapDrills.GetDrillRange(diameter, tpi, series), native.GetProperty("range"), label);
            for (var j = 0; j < internalClasses.Length; j++)
            {
                var toleranceClass = internalClasses[j];
                await MatchRange(() => UnifiedThreadTapDrills.GetDrillRange(diameter, tpi, series, toleranceClass),
                    native.GetProperty("internal_ranges")[j], $"{label} {toleranceClass}");
            }
        }
    }

    [Test]
    public async Task Should_match_native_predictions_when_hole_estimates_are_requested()
    {
        foreach (var native in (await Read("predicted")).EnumerateArray())
        {
            var designation = native[0].GetString()!;
            await Assert.That(UnifiedThreadCatalogue.TryParseDesignation(designation, out var size)).IsTrue();
            var drills = UnifiedThreadTapDrills.GetDrills(size, estimateMissingHoles: true)
                .Where(row => row.Table == UnifiedTapDrillTable.HandbookClass3B).ToArray();
            await Assert.That(drills.Length).IsEqualTo(native[1].GetArrayLength()).Because(designation);
            for (var i = 0; i < drills.Length; i++)
                await MatchDrill(drills[i], native[1][i], designation);
        }
    }

    [Test]
    public async Task Should_match_probable_oversize_and_hole_at_each_table_step_and_its_limits()
    {
        foreach (var caseData in (await Read("holes")).EnumerateArray())
        {
            var bits = ulong.Parse(caseData[0].GetString()!, NumberStyles.AllowHexSpecifier, CultureInfo.InvariantCulture);
            var diameter = BitConverter.UInt64BitsToDouble(bits);
            var note = $"diameter {diameter:R} in";
            await Assert.That(UnifiedThreadTapDrills.GetProbableOversize(diameter)).IsEqualTo(ReadOptionalDouble(caseData[1])).Because(note);
            await Assert.That(UnifiedThreadTapDrills.GetProbableHole(diameter)).IsEqualTo(ReadOptionalDouble(caseData[2])).Because(note);
        }
        await Assert.That(() => UnifiedThreadTapDrills.GetProbableHole(0)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => UnifiedThreadTapDrills.GetProbableOversize(double.PositiveInfinity)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => UnifiedThreadTapDrills.GetProbableOversize(double.BitIncrement(10_000))).Throws<ArgumentOutOfRangeException>();
    }

    [Test]
    [Arguments("custom-uns-integer", .25, 21)]
    [Arguments("custom-uns-fractional", .25, 21.25)]
    [Arguments("custom-uns-decimal", .4705, 27.5)]
    public async Task Should_match_formula_fallback_and_class_ranges_at_unlisted_sizes(string key, double diameter, double tpi)
    {
        var native = await Read(key);
        var selection = UnifiedThreadTapDrills.GetDefaultDrill(diameter, tpi, UnifiedThreadSeries.Uns);
        await Assert.That(selection.DiameterMillimetres).IsEqualTo(native.GetProperty("default").GetDouble()).Because(key);
        await Assert.That(selection.PublishedDrill).IsNull();
        await MatchRange(() => UnifiedThreadTapDrills.GetDrillRange(diameter, tpi, UnifiedThreadSeries.Uns), native.GetProperty("range"), key);
        foreach (var (toleranceClass, field) in new[]
        {
            (UnifiedThreadClass.B2, "b2"), (UnifiedThreadClass.B1, "b1"), (UnifiedThreadClass.A2, "a2"),
        })
        {
            await MatchRange(() => UnifiedThreadTapDrills.GetDrillRange(diameter, tpi, UnifiedThreadSeries.Uns, toleranceClass),
                native.GetProperty(field), $"{key} {toleranceClass}");
        }
    }

    private static async Task MatchRange(Func<(double Minimum, double Maximum)> getRange, JsonElement native, string label)
    {
        if (native.ValueKind == JsonValueKind.Array)
        {
            var actual = getRange();
            await Assert.That(actual.Minimum).IsEqualTo(native[0].GetDouble()).Because(label);
            await Assert.That(actual.Maximum).IsEqualTo(native[1].GetDouble()).Because(label);
            return;
        }
        if (native.GetString() == "not-found")
            await Assert.That(getRange).Throws<KeyNotFoundException>();
        else
        {
            await Assert.That(native.GetString()).IsEqualTo("invalid").Because(label);
            await Assert.That(getRange).Throws<ArgumentException>();
        }
    }

    private static async Task MatchDrill(UnifiedTapDrill drill, JsonElement native, string label)
    {
        var table = native[0].GetString() switch
        {
            "ISO 2306" => UnifiedTapDrillTable.Iso2306,
            "1B and 2B" => UnifiedTapDrillTable.HandbookClasses1BAnd2B,
            "3B" => UnifiedTapDrillTable.HandbookClass3B,
            _ => throw new InvalidDataException("Unexpected Rust tap drill class."),
        };
        await Assert.That(drill.Table).IsEqualTo(table).Because(label);
        await Assert.That(drill.DiameterInches).IsEqualTo(table == UnifiedTapDrillTable.Iso2306 ? null : native[1].GetDouble()).Because(label);
        await Assert.That(drill.DiameterMillimetres).IsEqualTo(native[2].GetDouble()).Because(label);
        await Assert.That(drill.FractionalInchName).IsEqualTo(native[3].GetString()).Because(label);
        await Assert.That(drill.PercentOfThread).IsEqualTo(native[4].GetInt32()).Because(label);
        await Assert.That(drill.ProbableOversizeInches).IsEqualTo(ReadOptionalDouble(native[5])).Because(label);
        await Assert.That(drill.ProbableHoleInches).IsEqualTo(ReadOptionalDouble(native[6])).Because(label);
        await Assert.That(drill.ProbableHoleMillimetres).IsEqualTo(ReadOptionalDouble(native[7])).Because(label);
        await Assert.That(drill.PercentAtProbableHole).IsEqualTo(native[8].ValueKind == JsonValueKind.Null ? null : native[8].GetInt32()).Because(label);
        await Assert.That(drill.IsMarkedOutsideIsoR235).IsEqualTo(native[9].GetBoolean()).Because(label);

        var editions = UnifiedTapDrillEditions.None;
        if (native[10].ValueKind != JsonValueKind.Null)
        {
            if (native[10][0].GetBoolean())
                editions |= UnifiedTapDrillEditions.Handbook1969;
            if (native[10][1].GetBoolean())
                editions |= UnifiedTapDrillEditions.FederalStandard1991;
        }
        await Assert.That(drill.Editions).IsEqualTo(editions).Because(label);

        var corrections = native[11];
        await Assert.That(drill.Corrections.Length).IsEqualTo(corrections.GetArrayLength()).Because(label);
        for (var i = 0; i < drill.Corrections.Length; i++)
        {
            var correction = drill.Corrections[i];
            await Assert.That(correction.Quantity.ToString()).IsEqualTo(corrections[i][0].GetString()).Because(label);
            await Assert.That(correction.Printed).IsEqualTo(corrections[i][1].GetDouble()).Because(label);
            await Assert.That(correction.Rule).IsEqualTo(corrections[i][2].GetDouble()).Because(label);
        }
    }

    private static double? ReadOptionalDouble(JsonElement value) => value.ValueKind == JsonValueKind.Null ? null : value.GetDouble();

    private static async Task<JsonElement> Read(string key) => (await SolidCoreReference.ReadRecord(Fixture, Override, key)).Record;
}
