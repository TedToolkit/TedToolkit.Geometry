using System.Globalization;
using System.Text.Json;

namespace TedToolkit.Geometry.Tests;

internal sealed class UnjThreadTests
{
    private const string Fixture = "unj_threads";
    private const string Override = "TEDTOOLKIT_UNJ_THREADS_REFERENCE";

    [Test]
    [Arguments(UnjThreadSeries.Unjc)]
    [Arguments(UnjThreadSeries.Unjf)]
    [Arguments(UnjThreadSeries.Unjef)]
    [Arguments(UnjThreadSeries.Unj8)]
    [Arguments(UnjThreadSeries.Unj12)]
    [Arguments(UnjThreadSeries.Unj16)]
    public async Task Should_match_the_listed_profiles_classes_and_printed_notes(UnjThreadSeries series)
    {
        var name = UnjThreadCatalogue.GetSeriesName(series);
        var reference = await Read(name);
        await Assert.That(UnjThreadCatalogue.GetSpecificationTable(series)).IsEqualTo(reference.GetProperty("table").GetString());
        await Assert.That(UnjThreadCatalogue.GetDesignationSymbol(series)).IsEqualTo(reference.GetProperty("symbol").GetString());
        await Assert.That(UnifiedThreadCatalogue.GetSeriesName(UnjThreadCatalogue.GetToleranceSeries(series)))
            .IsEqualTo(reference.GetProperty("unified").GetString());
        await Assert.That(UnjThreadCatalogue.TryParseSeries($" {name.ToLowerInvariant()} ", out var parsedSeries)).IsTrue();
        await Assert.That(parsedSeries).IsEqualTo(series);

        var expected = reference.GetProperty("sizes");
        var sizes = UnjThreadCatalogue.GetSizes(series);
        await Assert.That(sizes.Length).IsEqualTo(expected.GetArrayLength());
        for (var i = 0; i < sizes.Length; i++)
        {
            var size = sizes[i];
            var row = expected[i];
            var designation = row.GetProperty("designation").GetString()!;
            await Assert.That(size.Nominal.TenThousandths).IsEqualTo(row.GetProperty("size").GetUInt32()).Because(designation);
            await Assert.That(size.Tpi.Halves).IsEqualTo(row.GetProperty("tpi").GetUInt32()).Because(designation);
            await Assert.That(size.FormatNominal()).IsEqualTo(row.GetProperty("nominal").GetString());
            await Assert.That(size.ToString()).IsEqualTo(designation);
            await Assert.That(size.FormatFractionalDesignation()).IsEqualTo(row.GetProperty("spaced").GetString());
            await Assert.That(size.FormatFractionalDesignation(hyphenated: true)).IsEqualTo(row.GetProperty("hyphenated").GetString());
            await Assert.That(UnjThreadCatalogue.TryParseDesignation(designation, out var roundTripped)).IsTrue();
            await Assert.That(roundTripped).IsEqualTo(size);
            await Assert.That(UnjThreadCatalogue.TryFind(series, size.Nominal, size.Tpi, out var exact)).IsTrue();
            await Assert.That(exact).IsEqualTo(size);
            await MatchBasic(size.GetBasicDimensions, row.GetProperty("basic"), designation);
            foreach (var toleranceClass in Enum.GetValues<UnjThreadClass>())
            {
                await MatchLimits(() => size.GetClassLimits(toleranceClass), toleranceClass, row.GetProperty("classes")[(int)toleranceClass], designation);
            }
        }
    }

    [Test]
    public async Task Should_match_native_designations_and_numeric_lookup()
    {
        foreach (var row in (await Read("designations")).EnumerateArray())
        {
            var text = row[0].GetString()!;
            var found = UnjThreadCatalogue.TryParseDesignation(text, out var size);
            await MatchSize(found, size, row[1], text);
        }

        foreach (var row in (await Read("lookups")).EnumerateArray())
        {
            var inputs = row.GetProperty("inputs");
            var diameter = ParseBits(inputs[0]);
            var tpi = ParseBits(inputs[1]);
            var label = $"{diameter:R} at {tpi:R} threads per inch";
            var found = UnjThreadCatalogue.TryFind(diameter, tpi, out var size);
            await MatchSize(found, size, row.GetProperty("found"), label);
            var bySeries = row.GetProperty("series");
            foreach (var series in UnjThreadCatalogue.Series)
            {
                found = UnjThreadCatalogue.TryFind(series, diameter, tpi, out size);
                await MatchSize(found, size, bySeries[(int)series], label);
            }
        }
    }

    [Test]
    [Arguments("off-list")]
    [Arguments("outside-8unj")]
    [Arguments("loose-table-lookup")]
    [Arguments("without-retained-minimum")]
    [Arguments("different-tolerance-source")]
    [Arguments("coarse-internal-at-12")]
    [Arguments("fine-internal-just-over-12")]
    [Arguments("basic-major-limit")]
    [Arguments("strict-basic-root")]
    [Arguments("root-positive")]
    [Arguments("nonfinite")]
    [Arguments("zero-tpi")]
    public async Task Should_match_off_catalogue_limits_engagement_and_refusals(string key)
    {
        var native = await Read(key);
        var inputs = native.GetProperty("inputs");
        var diameter = ParseBits(inputs[0]);
        var tpi = ParseBits(inputs[1]);
        var useSpecification = native.GetProperty("printed").GetBoolean();
        await Assert.That(UnifiedThreadCatalogue.TryParseSeries(native.GetProperty("series").GetString(), out var series)).IsTrue();
        var toleranceClass = native.GetProperty("class").GetString() == "3A" ? UnjThreadClass.A3 : UnjThreadClass.B3;
        await MatchBasic(() => UnjThreadGeometry.GetBasicDimensions(diameter, tpi), native.GetProperty("basic"), key);
        await MatchLimits(() => UnjThreadGeometry.GetClassLimits(diameter, tpi, series, toleranceClass, useSpecification),
            toleranceClass, native.GetProperty("limits"), key);
    }

    private static async Task MatchBasic(Func<UnjThreadBasicDimensions> evaluate, JsonElement native, string note)
    {
        if (await MatchRefusal(evaluate, native, note))
            return;
        var basic = evaluate();
        double[] numbers =
        [
            basic.MajorDiameter, basic.Pitch, basic.ThreadsPerInch, basic.PitchDiameter, basic.InternalMinorDiameter,
            basic.ExternalMinorDiameter, basic.ExternalRootRadii.Minimum, basic.ExternalRootRadii.Maximum,
        ];
        for (var i = 0; i < numbers.Length; i++)
            await Assert.That(BitConverter.DoubleToUInt64Bits(numbers[i])).IsEqualTo(BitConverter.DoubleToUInt64Bits(ParseBits(native[i]))).Because(note);
        await Assert.That(basic.ExternalMinorDiameter > 0 && basic.ExternalMinorDiameter < basic.InternalMinorDiameter &&
            basic.InternalMinorDiameter < basic.PitchDiameter && basic.PitchDiameter < basic.MajorDiameter).IsTrue().Because(note);
        await Assert.That(basic.ExternalRootRadii.Minimum > 0 && basic.ExternalRootRadii.Maximum > basic.ExternalRootRadii.Minimum).IsTrue().Because(note);
    }

    private static async Task MatchLimits(Func<UnjThreadClassLimits> evaluate, UnjThreadClass toleranceClass, JsonElement native, string label)
    {
        var note = $"{label} {toleranceClass}";
        if (await MatchRefusal(evaluate, native, note))
            return;
        var row = evaluate();
        await Assert.That(row.ToleranceClass).IsEqualTo(toleranceClass).Because(note);
        await Assert.That(row.Side).IsEqualTo(toleranceClass == UnjThreadClass.A3 ? ThreadSide.External : ThreadSide.Internal).Because(note);
        await Assert.That(row.IsSpecificationRow).IsEqualTo(native.GetProperty("as_printed").GetBoolean()).Because(note);
        await Assert.That(row.Limits.GetIssue()).IsEqualTo(ThreadSizeLimitIssue.None).Because(note);
        double?[] values =
        [
            row.Allowance, row.PitchTolerance, row.Limits.Major.Minimum, row.Limits.Major.Maximum,
            row.Limits.Pitch.Minimum, row.Limits.Pitch.Maximum, row.Limits.Minor.Minimum, row.Limits.Minor.Maximum,
            row.ExternalRootRadii?.Minimum, row.ExternalRootRadii?.Maximum,
        ];
        var expected = native.GetProperty("values");
        for (var i = 0; i < values.Length; i++)
        {
            var value = expected[i];
            await Assert.That(values[i]).IsEqualTo(value.ValueKind == JsonValueKind.Null ? null : value.GetDouble()).Because($"{note}, quantity {i}");
        }

        var engagement = native.GetProperty("engagement");
        await Assert.That(row.Engagement.Kind).IsEqualTo(engagement[0].GetString() == "one"
            ? UnifiedThreadEngagementKind.OneDiameter : UnifiedThreadEngagementKind.NinePitches).Because(note);
        await Assert.That(row.Engagement.Length).IsEqualTo(ParseBits(engagement[1])).Because(note);
        await Assert.That(row.Engagement.BasisDiameter).IsEqualTo(ParseBits(engagement[2])).Because(note);

        var retained = native.GetProperty("kept");
        var misprints = native.GetProperty("misprints");
        await Assert.That(row.RetainedValues.Length).IsEqualTo(retained.GetArrayLength()).Because(note);
        await Assert.That(row.Misprints.Length).IsEqualTo(misprints.GetArrayLength()).Because(note);
        for (var i = 0; i < row.RetainedValues.Length; i++)
            await MatchNote(row.RetainedValues[i], retained[i], note);
        for (var i = 0; i < row.Misprints.Length; i++)
            await MatchNote(row.Misprints[i], misprints[i], note);
    }

    private static async Task<bool> MatchRefusal<TResult>(Func<TResult> evaluate, JsonElement native, string note)
    {
        if (native.ValueKind != JsonValueKind.Object)
            return false;
        if (native.TryGetProperty("range", out var range))
        {
            var error = await Assert.That(evaluate).Throws<ArgumentOutOfRangeException>();
            await Assert.That(error!.ParamName).IsEqualTo(range.GetString() == "diameter" ? "majorDiameter" : "threadsPerInch").Because(note);
            return true;
        }
        if (native.TryGetProperty("invalid", out var invalid))
        {
            var error = await Assert.That(evaluate).Throws<ArgumentException>();
            await Assert.That(error!.ParamName).IsEqualTo("threadsPerInch").Because(note);
            if (invalid.GetString()!.Contains("too coarse", StringComparison.Ordinal))
                await Assert.That(error.Message).Contains("too coarse");
            return true;
        }
        return false;
    }

    private static async Task MatchNote(UnjThreadLimitNote actual, JsonElement native, string label)
    {
        var quantity = native[0].GetString() switch
        {
            "major_max" => UnjThreadQuantity.MajorMaximum,
            "major_min" => UnjThreadQuantity.MajorMinimum,
            "pitch_max" => UnjThreadQuantity.PitchMaximum,
            "pitch_min" => UnjThreadQuantity.PitchMinimum,
            "minor_max" => UnjThreadQuantity.MinorMaximum,
            "minor_min" => UnjThreadQuantity.MinorMinimum,
            "root_radius_min" => UnjThreadQuantity.RootRadiusMinimum,
            "root_radius_max" => UnjThreadQuantity.RootRadiusMaximum,
            _ => throw new InvalidDataException("Unrecognized Rust UNJ quantity."),
        };
        await Assert.That(actual.Quantity).IsEqualTo(quantity).Because(label);
        await Assert.That(actual.Printed).IsEqualTo(ParseDecimal(native[1])).Because(label);
        await Assert.That(actual.Construction).IsEqualTo(ParseDecimal(native[2])).Because(label);
    }

    private static async Task MatchSize(bool found, UnjThreadSize size, JsonElement native, string label)
    {
        await Assert.That(found).IsEqualTo(native.ValueKind != JsonValueKind.Null).Because(label);
        if (!found)
            return;
        await Assert.That(UnjThreadCatalogue.GetSeriesName(size.Series)).IsEqualTo(native[0].GetString()).Because(label);
        await Assert.That(size.Nominal.TenThousandths).IsEqualTo(native[1].GetUInt32()).Because(label);
        await Assert.That(size.Tpi.Halves).IsEqualTo(native[2].GetUInt32()).Because(label);
    }

    private static double ParseBits(JsonElement value) =>
        BitConverter.UInt64BitsToDouble(ulong.Parse(value.GetString()!, NumberStyles.AllowHexSpecifier, CultureInfo.InvariantCulture));

    private static decimal ParseDecimal(JsonElement value) => value.ValueKind == JsonValueKind.String
        ? decimal.Parse(value.GetString()!, CultureInfo.InvariantCulture)
        : value.GetDecimal();

    private static async Task<JsonElement> Read(string key) => (await SolidCoreReference.ReadRecord(Fixture, Override, key)).Record;
}
