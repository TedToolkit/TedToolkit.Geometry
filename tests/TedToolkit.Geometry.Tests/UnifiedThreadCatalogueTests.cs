using System.Globalization;
using System.Text.Json;

namespace TedToolkit.Geometry.Tests;

internal sealed class UnifiedThreadCatalogueTests
{
    private const string Fixture = "unified_thread_catalogue";
    private const string Override = "TEDTOOLKIT_UNIFIED_THREAD_CATALOGUE_REFERENCE";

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
    public async Task Should_match_every_catalogue_member_and_table_row_in_order(UnifiedThreadSeries series)
    {
        var name = UnifiedThreadCatalogue.GetSeriesName(series);
        var native = await Read(name);
        await Assert.That(UnifiedThreadCatalogue.GetDesignationSymbol(series)).IsEqualTo(native.GetProperty("symbol").GetString());
        var nativePitch = native.GetProperty("pitch");
        await Assert.That(UnifiedThreadCatalogue.GetConstantPitch(series)).IsEqualTo(nativePitch.ValueKind == JsonValueKind.Null ? null : nativePitch.GetUInt16());
        await Assert.That(UnifiedThreadCatalogue.TryParseSeries($" \t{name.ToLowerInvariant()} ", out var parsedSeries)).IsTrue();
        await Assert.That(parsedSeries).IsEqualTo(series);

        var table = UnifiedThreadCatalogue.GetTableSizes(series);
        var tableRows = native.GetProperty("table");
        await Assert.That(table.Length).IsEqualTo(tableRows.GetArrayLength());
        for (var i = 0; i < table.Length; i++)
        {
            await Assert.That(table[i].Nominal.TenThousandths).IsEqualTo(tableRows[i][0].GetUInt32());
            await Assert.That(table[i].Tpi.Halves).IsEqualTo(tableRows[i][1].GetUInt32());
        }

        var sizes = UnifiedThreadCatalogue.GetSizes(series);
        var members = native.GetProperty("members");
        await Assert.That(sizes.Length).IsEqualTo(members.GetArrayLength());
        var classes = Enum.GetValues<UnifiedThreadClass>();
        for (var i = 0; i < sizes.Length; i++)
        {
            var expected = members[i];
            var size = sizes[i];
            var designation = expected.GetProperty("designation").GetString();
            var hyphenated = expected.GetProperty("hyphenated").GetString();
            await Assert.That(size.Series).IsEqualTo(series);
            await Assert.That(size.Nominal.TenThousandths).IsEqualTo(expected.GetProperty("size").GetUInt32());
            await Assert.That(size.Tpi.Halves).IsEqualTo(expected.GetProperty("tpi").GetUInt32());
            await Assert.That(size.ToString()).IsEqualTo(designation);
            await Assert.That(size.FormatDesignation(hyphenated: true)).IsEqualTo(hyphenated);
            await Assert.That(UnifiedThreadCatalogue.TryFind(series, size.Nominal, size.Tpi, out var exact)).IsTrue();
            await Assert.That(exact).IsEqualTo(size);
            await Assert.That(UnifiedThreadCatalogue.TryFind(series, size.Nominal.Inches, size.Tpi.Value, out var numeric)).IsTrue();
            await Assert.That(numeric).IsEqualTo(size);
            await Assert.That(UnifiedThreadCatalogue.TryParseDesignation(designation, out var spacedSize)).IsTrue();
            await Assert.That(spacedSize).IsEqualTo(size);
            await Assert.That(UnifiedThreadCatalogue.TryParseDesignation(hyphenated, out var hyphenatedSize)).IsTrue();
            await Assert.That(hyphenatedSize).IsEqualTo(size);

            var expectedClasses = expected.GetProperty("classes").EnumerateArray().Select(value => value.GetString());
            await Assert.That(size.GetAvailableClasses().Select(UnifiedThreadClasses.GetName).SequenceEqual(expectedClasses)).IsTrue();
            await Assert.That(size.IsOmittedFromStandardLimitsTable).IsEqualTo(expected.GetProperty("omitted").GetBoolean());
            for (var j = 0; j < classes.Length; j++)
                await Assert.That(size.IsPrintedInLimitsTable(classes[j])).IsEqualTo(expected.GetProperty("printed")[j].GetBoolean());

            await MatchBasic(size.GetBasicDimensions(), expected.GetProperty("basic"), size.ToString());
        }
    }

    [Test]
    public async Task Should_match_native_series_order_class_names_and_sides()
    {
        var native = await Read("summary");
        var expectedSeries = native.GetProperty("series").EnumerateArray().Select(value => value.GetString());
        var series = UnifiedThreadCatalogue.Series;
        await Assert.That(series.Select(UnifiedThreadCatalogue.GetSeriesName).SequenceEqual(expectedSeries)).IsTrue();
        await Assert.That(series.Sum(value => UnifiedThreadCatalogue.GetSizes(value).Length)).IsEqualTo(native.GetProperty("threads").GetInt32());
        var classes = Enum.GetValues<UnifiedThreadClass>();
        var entries = native.GetProperty("classes");
        await Assert.That(classes.Length).IsEqualTo(entries.GetArrayLength());
        for (var i = 0; i < classes.Length; i++)
        {
            var name = entries[i][0].GetString()!;
            await Assert.That(UnifiedThreadClasses.GetName(classes[i])).IsEqualTo(name);
            await Assert.That(UnifiedThreadClasses.GetSide(classes[i]).ToString()).IsEqualTo(entries[i][1].GetString());
            await Assert.That(UnifiedThreadClasses.TryParse($" \t{name.ToLowerInvariant()} ", out var parsed)).IsTrue();
            await Assert.That(parsed).IsEqualTo(classes[i]);
        }
        await Assert.That(UnifiedThreadCatalogue.TryParseSeries("UN", out _)).IsFalse();
        await Assert.That(UnifiedThreadClasses.TryParse("4A", out _)).IsFalse();
        await Assert.That(UnifiedThreadClasses.TryParse("2AB", out _)).IsFalse();
    }

    [Test]
    public async Task Should_match_native_designation_recognition()
    {
        foreach (var entry in (await Read("designations")).EnumerateArray())
        {
            var designation = entry[0].GetString();
            var found = UnifiedThreadCatalogue.TryParseDesignation(designation, out var size);
            await MatchFound(found, size, entry[1], designation ?? "");
        }
    }

    [Test]
    public async Task Should_match_native_numeric_size_lookup_around_the_diameter_and_thread_count_boundaries()
    {
        foreach (var entry in (await Read("lookups")).EnumerateArray())
        {
            var (diameter, threadCount) = ReadInputs(entry.GetProperty("bits"));
            var note = $"{diameter:R} in, {threadCount:R} TPI";
            var found = UnifiedThreadCatalogue.TryFind(diameter, threadCount, out var size);
            await MatchFound(found, size, entry.GetProperty("found"), note);
            var series = UnifiedThreadCatalogue.Series;
            for (var i = 0; i < series.Length; i++)
            {
                found = UnifiedThreadCatalogue.TryFind(series[i], diameter, threadCount, out size);
                await MatchFound(found, size, entry.GetProperty("by_series")[i], $"{series[i]} {note}");
            }
        }
    }

    [Test]
    public async Task Should_match_native_exact_sizes_and_pitch_labels()
    {
        foreach (var entry in (await Read("nominal-labels")).EnumerateArray())
        {
            var label = entry[0].GetString();
            var expected = entry[1];
            var parsed = UnifiedThreadNominalSize.TryParse(label, out var size);
            await Assert.That(parsed).IsEqualTo(expected.ValueKind != JsonValueKind.Null).Because(label ?? "null");
            if (!parsed)
                continue;
            await Assert.That(size.TenThousandths).IsEqualTo(expected[0].GetUInt32());
            await Assert.That(size.Number).IsEqualTo(expected[1].ValueKind == JsonValueKind.Null ? null : expected[1].GetInt32());
            await Assert.That(size.ToString()).IsEqualTo(expected[2].GetString());
            await Assert.That(size.Format(hyphenated: true)).IsEqualTo(expected[3].GetString());
        }

        foreach (var entry in (await Read("tpi-labels")).EnumerateArray())
        {
            var tpi = new UnifiedThreadTpi(entry[0].GetUInt32());
            await Assert.That(tpi.Value).IsEqualTo(entry[1].GetDouble());
            await Assert.That(tpi.ToString()).IsEqualTo(entry[2].GetString());
            await Assert.That(tpi.Format(hyphenated: true)).IsEqualTo(entry[3].GetString());
        }
    }

    [Test]
    public async Task Should_match_native_exact_construction_and_overflow()
    {
        var native = await Read("constructors");
        var gauge = native.GetProperty("gauge");
        for (var i = 0; i < gauge.GetArrayLength(); i++)
        {
            var number = i;
            if (gauge[i].ValueKind == JsonValueKind.Null)
                await Assert.That(() => UnifiedThreadNominalSize.FromNumber(number)).Throws<ArgumentOutOfRangeException>();
            else
                await Assert.That(UnifiedThreadNominalSize.FromNumber(number).TenThousandths).IsEqualTo(gauge[i].GetUInt32());
        }

        foreach (var entry in native.GetProperty("sixteenths").EnumerateArray())
        {
            var count = entry[0].GetUInt32();
            if (entry[1].ValueKind == JsonValueKind.Null)
                await Assert.That(() => UnifiedThreadNominalSize.FromSixteenths(count)).Throws<OverflowException>();
            else
                await Assert.That(UnifiedThreadNominalSize.FromSixteenths(count).TenThousandths).IsEqualTo(entry[1].GetUInt32());
        }

        foreach (var entry in native.GetProperty("whole").EnumerateArray())
            await Assert.That(UnifiedThreadTpi.FromWhole(entry[0].GetUInt16()).Halves).IsEqualTo(entry[1].GetUInt32());
    }

    [Test]
    [Arguments("basic-fractional-a")]
    [Arguments("basic-fractional-b")]
    [Arguments("basic-unlisted-count")]
    [Arguments("basic-maximum")]
    [Arguments("basic-not-finite")]
    [Arguments("basic-infinite-count")]
    [Arguments("basic-diameter-zero")]
    [Arguments("basic-count-zero")]
    [Arguments("basic-diameter-above-limit")]
    [Arguments("basic-count-above-limit")]
    [Arguments("basic-minor-at-zero")]
    [Arguments("basic-minor-above-zero")]
    [Arguments("basic-pitch-overflow")]
    public async Task Should_match_native_basic_dimensions_and_rejection_categories(string key)
    {
        var native = await Read(key);
        var (diameter, threadsPerInch) = ReadInputs(native.GetProperty("arguments"));
        var result = native.GetProperty("result");
        if (result.TryGetProperty("dimensions", out var dimensions))
        {
            await MatchBasic(UnifiedThreadGeometry.GetBasicDimensions(diameter, threadsPerInch), dimensions, key);
            return;
        }
        if (result.TryGetProperty("range", out var range))
        {
            var error = await Assert.That(() => UnifiedThreadGeometry.GetBasicDimensions(diameter, threadsPerInch)).Throws<ArgumentOutOfRangeException>();
            var parameter = range.GetString() == "diameter" ? "majorDiameter" : nameof(threadsPerInch);
            await Assert.That(error!.ParamName).IsEqualTo(parameter);
            return;
        }
        await Assert.That(result.GetProperty("invalid").GetString()).Contains("minor diameter");
        var invalid = await Assert.That(() => UnifiedThreadGeometry.GetBasicDimensions(diameter, threadsPerInch)).Throws<ArgumentException>();
        await Assert.That(invalid!.ParamName).IsEqualTo(nameof(threadsPerInch));
    }

    private static async Task MatchBasic(UnifiedThreadBasicDimensions actual, JsonElement native, string label)
    {
        double[] dimensions = [actual.MajorDiameter, actual.Pitch, actual.ThreadsPerInch, actual.PitchDiameter, actual.InternalMinorDiameter, actual.ExternalMinorDiameter];
        for (var i = 0; i < dimensions.Length; i++)
            await Assert.That(BitConverter.DoubleToUInt64Bits(dimensions[i])).IsEqualTo(ReadBits(native[i])).Because(label);
        await Assert.That(actual.ExternalMinorDiameter > 0 && actual.ExternalMinorDiameter < actual.InternalMinorDiameter &&
            actual.InternalMinorDiameter < actual.PitchDiameter && actual.PitchDiameter < actual.MajorDiameter).IsTrue().Because(label);
    }

    private static async Task MatchFound(bool found, UnifiedThreadSize size, JsonElement native, string note)
    {
        await Assert.That(found).IsEqualTo(native.ValueKind != JsonValueKind.Null).Because(note);
        if (!found)
            return;
        await Assert.That(UnifiedThreadCatalogue.GetSeriesName(size.Series)).IsEqualTo(native[0].GetString()).Because(note);
        await Assert.That(size.Nominal.TenThousandths).IsEqualTo(native[1].GetUInt32()).Because(note);
        await Assert.That(size.Tpi.Halves).IsEqualTo(native[2].GetUInt32()).Because(note);
    }

    private static (double Diameter, double Tpi) ReadInputs(JsonElement native) =>
        (BitConverter.UInt64BitsToDouble(ReadBits(native[0])), BitConverter.UInt64BitsToDouble(ReadBits(native[1])));

    private static ulong ReadBits(JsonElement value) => ulong.Parse(value.GetString()!, NumberStyles.AllowHexSpecifier, CultureInfo.InvariantCulture);

    private static async Task<JsonElement> Read(string key) => (await SolidCoreReference.ReadRecord(Fixture, Override, key)).Record;
}
