using System.Globalization;
using System.Text.Json;

namespace TedToolkit.Geometry.Tests;

internal sealed class AcmeThreadTests
{
    private const string Fixture = "acme_threads";
    private const string Override = "TEDTOOLKIT_ACME_THREADS_REFERENCE";

    [Test]
    [Arguments(AcmeThreadSeries.GeneralPurpose)]
    [Arguments(AcmeThreadSeries.Stub)]
    [Arguments(AcmeThreadSeries.SanitaryFitting)]
    public async Task Should_match_all_catalogue_sizes_and_fit_limits_on_both_sides(AcmeThreadSeries series)
    {
        var name = AcmeThreadCatalogue.GetSeriesName(series);
        var reference = await Read(name);
        var sizes = AcmeThreadCatalogue.GetSizes(series);
        await Assert.That(AcmeThreadCatalogue.TryParseSeries($" {name.ToUpperInvariant()} ", out var parsed)).IsTrue();
        await Assert.That(parsed).IsEqualTo(series);
        await Assert.That(sizes.Length).IsEqualTo(reference.GetArrayLength());
        for (var i = 0; i < sizes.Length; i++)
        {
            var size = sizes[i];
            var native = reference[i];
            var label = native.GetProperty("designation").GetString()!;
            await Assert.That(size.Nominal.TenThousandths).IsEqualTo(native.GetProperty("diameter").GetUInt32()).Because(label);
            await Assert.That(size.ThreadsPerInch).IsEqualTo(native.GetProperty("tpi").GetUInt16()).Because(label);
            await Assert.That(size.FormatNominal()).IsEqualTo(native.GetProperty("nominal").GetString());
            await Assert.That(size.FittingSize).IsEqualTo(native.GetProperty("fitting").GetString());
            await Assert.That(size.ToString()).IsEqualTo(label);
            await Assert.That(AcmeThreadCatalogue.TryParseDesignation(label, out var fromDesignation)).IsTrue();
            await Assert.That(fromDesignation).IsEqualTo(size);
            await Assert.That(AcmeThreadCatalogue.TryFind(series, size.Nominal, size.ThreadsPerInch, out var fromExactSize)).IsTrue();
            await Assert.That(fromExactSize).IsEqualTo(size);
            await MatchBasic(size.GetBasicDimensions, native.GetProperty("basic"), label);

            var classes = size.GetAvailableClasses();
            var nativeClasses = native.GetProperty("classes");
            await Assert.That(classes.Length).IsEqualTo(nativeClasses.GetArrayLength()).Because(label);
            for (var j = 0; j < classes.Length; j++)
            {
                var toleranceClass = classes[j];
                var row = nativeClasses[j];
                await Assert.That(AcmeThreadClasses.GetName(toleranceClass)).IsEqualTo(row[0].GetString());
                await MatchLimits(() => size.GetClassLimits(toleranceClass, ThreadSide.External), row[1], label);
                await MatchLimits(() => size.GetClassLimits(toleranceClass, ThreadSide.Internal), row[2], label);
            }
        }
    }

    [Test]
    public async Task Should_match_the_class_compatibility_matrix_and_series_standing()
    {
        var native = await Read("classes");
        var classes = Enum.GetValues<AcmeThreadClass>();
        await Assert.That(classes.Length).IsEqualTo(native.GetArrayLength());
        for (var i = 0; i < classes.Length; i++)
        {
            var toleranceClass = classes[i];
            var row = native[i];
            var name = row.GetProperty("name").GetString()!;
            await Assert.That(AcmeThreadClasses.TryParse($" {name.ToLowerInvariant()} ", out var parsed)).IsTrue();
            await Assert.That(parsed).IsEqualTo(toleranceClass);
            await Assert.That(AcmeThreadClasses.IsCentralizing(toleranceClass)).IsEqualTo(row.GetProperty("centralizing").GetBoolean());
            await Assert.That(AcmeThreadClasses.UsesReducedDiameter(toleranceClass)).IsEqualTo(row.GetProperty("reduced").GetBoolean());
            await Assert.That(AcmeThreadClasses.GetExternalMates(toleranceClass).Select(AcmeThreadClasses.GetName)
                .SequenceEqual(row.GetProperty("external").EnumerateArray().Select(value => value.GetString()))).IsTrue();
            await Assert.That(AcmeThreadClasses.GetInternalMates(toleranceClass).Select(AcmeThreadClasses.GetName)
                .SequenceEqual(row.GetProperty("internal").EnumerateArray().Select(value => value.GetString()))).IsTrue();
            foreach (var series in AcmeThreadCatalogue.Series)
                await Assert.That(AcmeThreadClasses.IsInSeries(toleranceClass, series))
                    .IsEqualTo(row.GetProperty("series")[(int)series].GetBoolean()).Because(name);
        }
    }

    [Test]
    public async Task Should_match_fractional_and_sanitary_designations_and_numeric_lookup()
    {
        foreach (var native in (await Read("designations")).EnumerateArray())
        {
            var label = native[0].GetString()!;
            var found = AcmeThreadCatalogue.TryParseDesignation(label, out var size);
            await MatchFound(found, size, native[1], label);
        }

        foreach (var native in (await Read("lookups")).EnumerateArray())
        {
            var inputs = native.GetProperty("inputs");
            var diameter = ReadDouble(inputs[0]);
            var tpi = ReadDouble(inputs[1]);
            var label = $"{diameter:R} at {tpi:R} threads per inch";
            var found = AcmeThreadCatalogue.TryFind(diameter, tpi, out var size);
            await MatchFound(found, size, native.GetProperty("found"), label);
            var seriesRows = native.GetProperty("series");
            foreach (var series in AcmeThreadCatalogue.Series)
            {
                found = AcmeThreadCatalogue.TryFind(series, diameter, tpi, out size);
                await MatchFound(found, size, seriesRows[(int)series], $"{series} {label}");
            }
        }
    }

    [Test]
    [Arguments("g-off-table")]
    [Arguments("stub-clearance-threshold")]
    [Arguments("stub-clearance-fine-side")]
    [Arguments("centralizing-smallest")]
    [Arguments("centralizing-below-range")]
    [Arguments("reduced-diameter")]
    [Arguments("reduced-diameter-own-mate")]
    [Arguments("sanitary-off-table")]
    [Arguments("wrong-class")]
    [Arguments("basic-domain-wider-than-limits")]
    [Arguments("maximum-basic")]
    [Arguments("coarse-invalid")]
    [Arguments("too-fine-for-groove")]
    [Arguments("nonfinite")]
    public async Task Should_match_custom_geometry_domain_and_fit_boundaries(string key)
    {
        var native = await Read(key);
        var inputs = native.GetProperty("inputs");
        var diameter = ReadDouble(inputs[0]);
        var tpi = ReadDouble(inputs[1]);
        await Assert.That(AcmeThreadCatalogue.TryParseSeries(native.GetProperty("series").GetString(), out var series)).IsTrue();
        await Assert.That(AcmeThreadClasses.TryParse(native.GetProperty("class").GetString(), out var toleranceClass)).IsTrue();
        var side = native.GetProperty("side").GetString() == "External" ? ThreadSide.External : ThreadSide.Internal;
        await MatchBasic(() => AcmeThreadGeometry.GetBasicDimensions(series, diameter, tpi), native.GetProperty("basic"), key);
        await MatchLimits(() => AcmeThreadGeometry.GetClassLimits(series, diameter, tpi, toleranceClass, side), native.GetProperty("limits"), key);
    }

    private static async Task MatchBasic(Func<AcmeThreadBasicDimensions> getBasic, JsonElement native, string note)
    {
        if (native.ValueKind == JsonValueKind.Object && await MatchRefusal(getBasic, native, note))
            return;
        var basic = getBasic();
        double[] values = [basic.MajorDiameter, basic.Pitch, basic.Height, basic.PitchDiameter, basic.MinorDiameter];
        for (var i = 0; i < values.Length; i++)
            await Assert.That(BitConverter.DoubleToUInt64Bits(values[i])).IsEqualTo(ReadBits(native[i])).Because(note);
        await Assert.That(basic.MajorDiameter > basic.PitchDiameter && basic.PitchDiameter > basic.MinorDiameter && basic.MinorDiameter > 0)
            .IsTrue().Because(note);
    }

    private static async Task MatchLimits(Func<AcmeThreadClassLimits> getLimits, JsonElement native, string note)
    {
        if (await MatchRefusal(getLimits, native, note))
            return;
        var actual = getLimits();
        await Assert.That(AcmeThreadClasses.GetName(actual.ToleranceClass)).IsEqualTo(native.GetProperty("class").GetString()).Because(note);
        await Assert.That(actual.Side.ToString()).IsEqualTo(native.GetProperty("side").GetString()).Because(note);
        var allowance = native.GetProperty("allowance");
        await Assert.That(actual.Allowance).IsEqualTo(allowance.ValueKind == JsonValueKind.Null ? null : allowance.GetDouble()).Because(note);
        await Assert.That(actual.PitchTolerance).IsEqualTo(native.GetProperty("pitchTolerance").GetDouble()).Because(note);
        await Assert.That(actual.BasicMajorDiameter).IsEqualTo(native.GetProperty("basicMajor").GetDouble()).Because(note);
        await Assert.That(actual.Diameters.GetIssue()).IsEqualTo(ThreadSizeLimitIssue.None).Because(note);
        double?[] values = [actual.Diameters.Major.Minimum, actual.Diameters.Major.Maximum, actual.Diameters.Pitch.Minimum,
            actual.Diameters.Pitch.Maximum, actual.Diameters.Minor.Minimum, actual.Diameters.Minor.Maximum];
        var limits = native.GetProperty("limits");
        for (var i = 0; i < values.Length; i++)
            await Assert.That(values[i]).IsEqualTo(limits[i].GetDouble()).Because($"{note}, limit {i}");
        var retained = native.GetProperty("retained");
        var misprints = native.GetProperty("misprints");
        await Assert.That(actual.RetainedValues.Length).IsEqualTo(retained.GetArrayLength()).Because(note);
        await Assert.That(actual.Misprints.Length).IsEqualTo(misprints.GetArrayLength()).Because(note);
        for (var i = 0; i < actual.RetainedValues.Length; i++)
            await MatchNote(actual.RetainedValues[i], retained[i], note);
        for (var i = 0; i < actual.Misprints.Length; i++)
            await MatchNote(actual.Misprints[i], misprints[i], note);
    }

    private static async Task<bool> MatchRefusal<TResult>(Func<TResult> evaluate, JsonElement native, string note)
    {
        if (native.TryGetProperty("range", out var range))
        {
            var error = await Assert.That(evaluate).Throws<ArgumentOutOfRangeException>();
            await Assert.That(error!.ParamName).IsEqualTo(range.GetString() == "diameter" ? "majorDiameter" : "threadsPerInch").Because(note);
            return true;
        }
        if (native.TryGetProperty("invalid", out _))
        {
            await Assert.That(evaluate).Throws<ArgumentException>();
            return true;
        }
        if (native.TryGetProperty("notFound", out _))
        {
            await Assert.That(evaluate).Throws<KeyNotFoundException>();
            return true;
        }
        return false;
    }

    private static async Task MatchNote(AcmeThreadLimitNote actual, JsonElement native, string note)
    {
        var quantity = native[0].GetString() switch
        {
            "MajorMax" => AcmeThreadQuantity.MajorMaximum,
            "MajorMin" => AcmeThreadQuantity.MajorMinimum,
            "PitchMax" => AcmeThreadQuantity.PitchMaximum,
            "PitchMin" => AcmeThreadQuantity.PitchMinimum,
            "MinorMax" => AcmeThreadQuantity.MinorMaximum,
            "MinorMin" => AcmeThreadQuantity.MinorMinimum,
            _ => throw new InvalidDataException("Unexpected Rust Acme quantity."),
        };
        var printed = native[1].ValueKind == JsonValueKind.String ? double.Parse(native[1].GetString()!, CultureInfo.InvariantCulture) : native[1].GetDouble();
        await Assert.That(actual.Quantity).IsEqualTo(quantity).Because(note);
        await Assert.That(actual.PrintedValue).IsEqualTo(printed).Because(note);
        await Assert.That(actual.Construction).IsEqualTo(native[2].GetDouble()).Because(note);
    }

    private static async Task MatchFound(bool found, AcmeThreadSize size, JsonElement native, string note)
    {
        await Assert.That(found).IsEqualTo(native.ValueKind != JsonValueKind.Null).Because(note);
        if (!found)
            return;
        await Assert.That(AcmeThreadCatalogue.GetSeriesName(size.Series)).IsEqualTo(native[0].GetString()).Because(note);
        await Assert.That(size.Nominal.TenThousandths).IsEqualTo(native[1].GetUInt32()).Because(note);
        await Assert.That(size.ThreadsPerInch).IsEqualTo(native[2].GetUInt16()).Because(note);
    }

    private static double ReadDouble(JsonElement value) => BitConverter.UInt64BitsToDouble(ReadBits(value));

    private static ulong ReadBits(JsonElement value) => ulong.Parse(value.GetString()!, NumberStyles.AllowHexSpecifier, CultureInfo.InvariantCulture);

    private static async Task<JsonElement> Read(string key) => (await SolidCoreReference.ReadRecord(Fixture, Override, key)).Record;
}
