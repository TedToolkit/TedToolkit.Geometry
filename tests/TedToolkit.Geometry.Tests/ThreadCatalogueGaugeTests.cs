using System.Text.Json;

namespace TedToolkit.Geometry.Tests;

internal sealed class ThreadCatalogueGaugeTests
{
    private const string Fixture = "thread_catalogue_gauges";
    private const string Override = "TEDTOOLKIT_THREAD_CATALOGUE_GAUGES_REFERENCE";

    [Test]
    [Arguments("BsptR")]
    [Arguments("BsptInternal")]
    [Arguments("Npt")]
    [Arguments("Nptf")]
    [Arguments("gauge-refusals")]
    public async Task Should_match_taper_gauge_data_and_reject_parallel_or_wrong_side_classes(string key)
    {
        foreach (var row in (await Read(key)).EnumerateArray())
        {
            var designation = row[0].GetString()!;
            var toleranceClass = ReadClass(row[1], row[2]);
            var description = $"{designation} {toleranceClass.Side}";
            var native = row[3];
            var found = ThreadCatalogue.TryGetTaperGauge(designation, toleranceClass, out var gauge);
            await Assert.That(found).IsEqualTo(native.ValueKind != JsonValueKind.Null).Because(description);
            if (!found)
                continue;
            if (native[0].GetString() == "Iso")
            {
                await Assert.That(gauge.Iso.HasValue && !gauge.American.HasValue).IsTrue().Because(description);
                await MatchIso(gauge.Iso!.Value, native, toleranceClass.Side, description);
            }
            else
            {
                await Assert.That(gauge.American.HasValue && !gauge.Iso.HasValue).IsTrue().Because(description);
                await MatchAmerican(gauge.American!.Value, native, toleranceClass.Side, description);
            }
        }
    }

    [Test]
    public async Task Should_match_default_and_class_specific_drill_ranges_in_millimetres()
    {
        foreach (var row in (await Read("drill-ranges")).EnumerateArray())
        {
            var designation = row[0].GetString()!;
            foreach (var value in row[1].EnumerateArray())
            {
                ThreadCatalogueClass? toleranceClass = value[0].ValueKind == JsonValueKind.Null ? null : ReadClass(value[0], value[1]);
                var description = $"{designation} {toleranceClass}";
                var found = ThreadCatalogue.TryGetTapDrillRange(designation, out var diameter, toleranceClass);
                await Assert.That(found).IsEqualTo(value[2].ValueKind != JsonValueKind.Null).Because(description);
                if (found)
                    await SplineSpaceTests.Match([diameter.Minimum, diameter.Maximum], Numbers(value[2]), description);
            }
        }
    }

    private static async Task MatchIso(IsoPipeThreadGauge gauge, JsonElement native, ThreadSide side, string description)
    {
        await Assert.That(gauge.Side).IsEqualTo(side).Because(description);
        var dimensions = gauge.GaugeDiameters;
        await SplineSpaceTests.Match([dimensions.MajorDiameter, dimensions.PitchDiameter, dimensions.MinorDiameter, dimensions.ExactPitch, dimensions.Height],
            Numbers(native[1]), description);
        await Assert.That(gauge.Tolerance.Quarters).IsEqualTo(native[2].GetByte()).Because(description);
        await Assert.That(gauge.ToleranceMillimetres).IsEqualTo(native[3].GetDouble()).Within(1e-12).Because(description);
        await Assert.That(gauge.Length.HasValue).IsEqualTo(native[4].ValueKind != JsonValueKind.Null).Because(description);
        if (gauge.Length is { } length)
            await SplineSpaceTests.Match([length.Nominal, length.Minimum, length.Maximum], Numbers(native[4]), description);
        var expectedQuarters = native[5].ValueKind == JsonValueKind.Null ? (byte?)null : native[5].GetByte();
        await Assert.That(gauge.FittingAllowance?.Quarters).IsEqualTo(expectedQuarters).Because(description);
        await MatchOptional(gauge.FittingAllowanceMillimetres, native[6], description);
        await Assert.That(gauge.UsefulThreadLengths.HasValue).IsEqualTo(native[7].ValueKind != JsonValueKind.Null).Because(description);
        if (gauge.UsefulThreadLengths is { } useful)
            await SplineSpaceTests.Match([useful.AtNominalGauge, useful.AtShortestGauge, useful.AtLongestGauge], Numbers(native[7]), description);
        await MatchOptional(gauge.GaugePlaneBehindFace, native[8], description);
    }

    private static async Task MatchAmerican(AmericanPipeThreadGauge gauge, JsonElement native, ThreadSide side, string description)
    {
        await Assert.That(gauge.Side).IsEqualTo(side).Because(description);
        await Assert.That(gauge.Plane.ToString()).IsEqualTo(native[1].GetString()).Because(description);
        await Assert.That(gauge.ToleranceTurns).IsEqualTo(native[2].GetByte()).Because(description);
        await SplineSpaceTests.Match([gauge.BasicPitchDiameter, gauge.EquivalentPitchDiameter.Minimum, gauge.EquivalentPitchDiameter.Maximum,
            gauge.BasicTaperInchesPerFoot], Numbers(native[3]), description);
        var form = gauge.Form;
        await Assert.That(form.AngleReference.ToString()).IsEqualTo(native[4].GetString()).Because(description);
        await SplineSpaceTests.Match([form.TaperInchesPerFoot.Minimum, form.TaperInchesPerFoot.Maximum, form.ThreadHeight.Minimum,
            form.ThreadHeight.Maximum, form.CrestTruncation.Minimum, form.CrestTruncation.Maximum, form.RootTruncation.Minimum, form.RootTruncation.Maximum,
            form.CrestFlat.Minimum, form.CrestFlat.Maximum, form.RootFlat.Minimum, form.RootFlat.Maximum, form.LeadTolerance, form.AngleToleranceDegrees],
            Numbers(native[5]), description);
    }

    private static async Task MatchOptional(double? actual, JsonElement native, string description)
    {
        await Assert.That(actual.HasValue).IsEqualTo(native.ValueKind != JsonValueKind.Null).Because(description);
        if (actual is { } value)
            await Assert.That(value).IsEqualTo(native.GetDouble()).Within(1e-12).Because(description);
    }

    private static ThreadCatalogueClass ReadClass(JsonElement name, JsonElement side) => new(name.GetString()!, Enum.Parse<ThreadSide>(side.GetString()!));
    private static double[] Numbers(JsonElement array) => [.. array.EnumerateArray().Select(value => value.GetDouble())];
    private static async Task<JsonElement> Read(string key) => (await SolidCoreReference.ReadRecord(Fixture, Override, key)).Record;
}
