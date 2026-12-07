using System.Globalization;
using System.Text.Json;

namespace TedToolkit.Geometry.Tests;

internal sealed class StiThreadTests
{
    private const string Fixture = "sti_threads";
    private const string Override = "TEDTOOLKIT_STI_THREADS_REFERENCE";

    [Test]
    [Arguments(StiThreadSeries.InchCoarse)]
    [Arguments(StiThreadSeries.InchFine)]
    [Arguments(StiThreadSeries.InchOther)]
    [Arguments(StiThreadSeries.MetricCoarse)]
    [Arguments(StiThreadSeries.MetricFine)]
    public async Task Should_match_each_tapped_hole_its_insert_screw_and_the_published_class_limits(StiThreadSeries series)
    {
        var name = StiThreadCatalogue.GetSeriesName(series);
        var native = await Read(name);
        var isInch = native.GetProperty("inch").GetBoolean();
        await Assert.That(StiThreadCatalogue.TryParseSeries($" {name.ToUpperInvariant()} ", out var parsed)).IsTrue();
        await Assert.That(parsed).IsEqualTo(series);

        var sizes = StiThreadCatalogue.GetSizes(series);
        var nativeSizes = native.GetProperty("sizes");
        await Assert.That(sizes.Length).IsEqualTo(nativeSizes.GetArrayLength());
        for (var i = 0; i < sizes.Length; i++)
        {
            var size = sizes[i];
            var row = nativeSizes[i];
            var designation = row.GetProperty("designation").GetString()!;
            await Assert.That(size.Unit).IsEqualTo(isInch ? StiThreadUnit.Inch : StiThreadUnit.Millimetre).Because(designation);
            await Assert.That(size.Series).IsEqualTo(series).Because(designation);
            await Assert.That(size.ToString()).IsEqualTo(designation);
            await Assert.That(size.FormatNominal()).IsEqualTo(row.GetProperty("nominal").GetString());
            await Assert.That(size.IsInactiveForNewDesign).IsEqualTo(row.GetProperty("inactive").GetBoolean());
            var tpi = row.GetProperty("tpi");
            await Assert.That((double?)size.ThreadsPerInch).IsEqualTo(tpi.ValueKind == JsonValueKind.Null ? null : tpi.GetDouble()).Because(designation);
            await Assert.That(size.UnifiedScrew?.ToString()).IsEqualTo(row.GetProperty("screw").GetString());
            await Assert.That(StiThreadCatalogue.TryParseDesignation(designation, out var roundTripped)).IsTrue();
            await Assert.That(roundTripped).IsEqualTo(size);

            var basic = size.GetBasicDimensions();
            double[] actual = [basic.NominalDiameter, basic.Pitch, basic.MajorDiameter, basic.PitchDiameter, basic.MinorDiameter];
            var expected = row.GetProperty("basic");
            for (var j = 0; j < actual.Length; j++)
                await Assert.That(BitConverter.DoubleToUInt64Bits(actual[j])).IsEqualTo(ReadBits(expected[j])).Because(designation);
            await Assert.That(basic.MajorDiameter > basic.PitchDiameter && basic.PitchDiameter > basic.MinorDiameter &&
                basic.MinorDiameter > basic.NominalDiameter).IsTrue().Because(designation);

            var classes = row.GetProperty("classes").EnumerateArray().Select(item => item.GetString());
            await Assert.That(size.GetAvailableClasses().Select(value => value == StiThreadClass.B2 ? "2B" : "3B").SequenceEqual(classes)).IsTrue();
            foreach (var toleranceClass in Enum.GetValues<StiThreadClass>())
            {
                await MatchLimits(() => size.GetClassLimits(toleranceClass), toleranceClass,
                    row.GetProperty("limits")[(int)toleranceClass], designation);
            }
        }
    }

    [Test]
    public async Task Should_match_designation_recognition_and_the_inch_and_metric_lookup_windows()
    {
        foreach (var row in (await Read("designations")).EnumerateArray())
        {
            var designation = row[0].GetString()!;
            var found = StiThreadCatalogue.TryParseDesignation(designation, out var size);
            await MatchFound(found, size, row[1], designation);
        }

        foreach (var isInch in new[] { true, false })
        foreach (var row in (await Read(isInch ? "inch-lookups" : "metric-lookups")).EnumerateArray())
        {
            var nominal = ReadDouble(row[0][0]);
            var pitchOrCount = ReadDouble(row[0][1]);
            var found = isInch ? StiThreadCatalogue.TryFindInch(nominal, pitchOrCount, out var size)
                : StiThreadCatalogue.TryFindMetric(nominal, pitchOrCount, out size);
            await MatchFound(found, size, row[1], $"{nominal:R} by {pitchOrCount:R}");
        }
    }

    [Test]
    [Arguments("unlisted")]
    [Arguments("series-match-window")]
    [Arguments("scaled-rounding-epsilon")]
    [Arguments("limit-2b-12")]
    [Arguments("limit-2b-7")]
    [Arguments("fine-deduction-36")]
    [Arguments("fine-deduction-36-below")]
    [Arguments("fine-deduction-32")]
    [Arguments("fine-deduction-32-below")]
    [Arguments("nonpositive-2b-minor-tolerance")]
    [Arguments("coarse-invalid-screw")]
    [Arguments("fine-invalid-screw")]
    [Arguments("nonfinite")]
    [Arguments("formula-only")]
    public async Task Should_match_limit_construction_refusals_and_class_deductions(string key)
    {
        var native = await Read(key);
        var (diameter, tpi) = (ReadDouble(native.GetProperty("inputs")[0]), ReadDouble(native.GetProperty("inputs")[1]));
        var toleranceClass = native.GetProperty("class").GetString() == "2B" ? StiThreadClass.B2 : StiThreadClass.B3;
        var asPrinted = native.GetProperty("asPrinted").GetBoolean();
        await MatchLimits(() => StiThreadGeometry.GetInchClassLimits(diameter, tpi, toleranceClass, asPrinted),
            toleranceClass, native.GetProperty("limits"), key);
    }

    private static async Task MatchLimits(Func<StiThreadClassLimits> evaluate, StiThreadClass toleranceClass, JsonElement native, string label)
    {
        if (native.TryGetProperty("notFound", out _))
        {
            await Assert.That(evaluate).Throws<KeyNotFoundException>();
            return;
        }
        if (native.TryGetProperty("range", out var range))
        {
            var error = await Assert.That(evaluate).Throws<ArgumentOutOfRangeException>();
            await Assert.That(error!.ParamName).IsEqualTo(range.GetString() == "diameter" ? "nominalDiameter" : "threadsPerInch").Because(label);
            return;
        }
        if (native.TryGetProperty("invalid", out _))
        {
            await Assert.That(evaluate).Throws<ArgumentException>();
            return;
        }

        var actual = evaluate();
        var note = $"{label} {toleranceClass}";
        await Assert.That(actual.ToleranceClass).IsEqualTo(toleranceClass).Because(note);
        await Assert.That(actual.Diameters.GetIssue()).IsEqualTo(ThreadSizeLimitIssue.None).Because(note);
        double?[] diameters =
        [
            actual.Diameters.Major.Minimum, actual.Diameters.Major.Maximum, actual.Diameters.Pitch.Minimum, actual.Diameters.Pitch.Maximum,
            actual.Diameters.Minor.Minimum, actual.Diameters.Minor.Maximum,
        ];
        var values = native.GetProperty("values");
        for (var i = 0; i < diameters.Length; i++)
            await Assert.That(diameters[i]).IsEqualTo(values[i].GetDouble()).Because($"{note}, bound {i}");
        await Assert.That(actual.ScrewPitchTolerance).IsEqualTo(native.GetProperty("tolerance").GetDouble()).Because(note);
        await Assert.That(actual.PitchToleranceDeduction).IsEqualTo(native.GetProperty("deduction").GetDouble()).Because(note);
        await Assert.That(actual.MinorTolerance).IsEqualTo(native.GetProperty("minorTolerance").GetDouble()).Within(1e-14).Because(note);
        await Assert.That(actual.IsSpecificationRow).IsEqualTo(native.GetProperty("printed").GetBoolean()).Because(note);
        var corrections = native.GetProperty("kept");
        await Assert.That(actual.Corrections.Length).IsEqualTo(corrections.GetArrayLength()).Because(note);
        for (var i = 0; i < actual.Corrections.Length; i++)
        {
            var expected = corrections[i];
            var quantity = expected[0].GetString() switch
            {
                "MajorMax" => StiThreadQuantity.MajorMaximum,
                "MajorMin" => StiThreadQuantity.MajorMinimum,
                "PitchMax" => StiThreadQuantity.PitchMaximum,
                "PitchMin" => StiThreadQuantity.PitchMinimum,
                "MinorMax" => StiThreadQuantity.MinorMaximum,
                "MinorMin" => StiThreadQuantity.MinorMinimum,
                _ => throw new InvalidDataException("Unexpected Rust STI quantity."),
            };
            var correction = actual.Corrections[i];
            await Assert.That(correction.Quantity).IsEqualTo(quantity).Because(note);
            await Assert.That(correction.PrintedValue).IsEqualTo(expected[1].GetDouble()).Because(note);
            await Assert.That(correction.Construction).IsEqualTo(expected[2].GetDouble()).Because(note);
        }
    }

    private static async Task MatchFound(bool found, StiThreadSize size, JsonElement expected, string label)
    {
        await Assert.That(found).IsEqualTo(expected.ValueKind != JsonValueKind.Null).Because(label);
        if (!found)
            return;
        await Assert.That(StiThreadCatalogue.GetSeriesName(size.Series)).IsEqualTo(expected[0].GetString()).Because(label);
        await Assert.That(size.ToString()).IsEqualTo(expected[1].GetString()).Because(label);
    }

    private static double ReadDouble(JsonElement value) => BitConverter.UInt64BitsToDouble(ReadBits(value));

    private static ulong ReadBits(JsonElement value) => ulong.Parse(value.GetString()!, NumberStyles.AllowHexSpecifier, CultureInfo.InvariantCulture);

    private static async Task<JsonElement> Read(string key) => (await SolidCoreReference.ReadRecord(Fixture, Override, key)).Record;
}
