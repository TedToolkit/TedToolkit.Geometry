using System.Globalization;
using System.Text.Json;

namespace TedToolkit.Geometry.Tests;

internal sealed class IsoMetricThreadToleranceTests
{
    private const string Fixture = "iso_metric_tolerances";
    private const string Override = "TEDTOOLKIT_ISO_METRIC_TOLERANCES_REFERENCE";

    [Test]
    [Arguments("crest-external-min", .2, ThreadSide.External, 4)]
    [Arguments("crest-external-8", .8, ThreadSide.External, 8)]
    [Arguments("crest-external-max", 8.0, ThreadSide.External, 6)]
    [Arguments("crest-internal-5", .25, ThreadSide.Internal, 5)]
    [Arguments("crest-internal-8", .8, ThreadSide.Internal, 8)]
    [Arguments("crest-internal-form-switch", 1.0, ThreadSide.Internal, 7)]
    [Arguments("crest-internal-off-list", .431, ThreadSide.Internal, 4)]
    [Arguments("crest-invalid-grade", 1.5, ThreadSide.External, 5)]
    [Arguments("crest-below-grade-pitch", .299999998, ThreadSide.Internal, 6)]
    [Arguments("crest-at-grade-pitch", .2999999995, ThreadSide.Internal, 6)]
    [Arguments("crest-outside-pitch", 8.001, ThreadSide.External, 6)]
    public async Task Should_match_the_native_crest_formula_and_grade_boundaries(string key, double pitch, ThreadSide side, int grade) =>
        await MatchTolerance(key, () => IsoMetricThreadTolerance.GetCrestTolerance(pitch, side, grade));

    [Test]
    [Arguments("pitch-first-band", 1.4, .25, ThreadSide.External, 6)]
    [Arguments("pitch-next-band", 1.4, .25, ThreadSide.External, 6)]
    [Arguments("pitch-band-edge", 11.2, 1.5, ThreadSide.Internal, 6)]
    [Arguments("pitch-last-band", 355.0, 8.0, ThreadSide.External, 9)]
    [Arguments("pitch-internal-8-formula", 36.0, 1.0, ThreadSide.Internal, 8)]
    [Arguments("pitch-external-low", 1.1, .2, ThreadSide.External, 3)]
    [Arguments("pitch-outside-diameter", .99, 1.0, ThreadSide.External, 4)]
    [Arguments("pitch-below-grade", 10.0, .34, ThreadSide.External, 7)]
    [Arguments("pitch-nonfinite", 10.0, double.NaN, ThreadSide.External, 4)]
    public async Task Should_match_the_native_pitch_formula_on_both_sides_of_band_boundaries(
        string key, double diameter, double pitch, ThreadSide side, int grade)
    {
        var nominal = key == "pitch-next-band" ? Math.BitIncrement(diameter) : diameter;
        await MatchTolerance(key, () => IsoMetricThreadTolerance.GetPitchTolerance(nominal, pitch, side, grade));
    }

    [Test]
    [Arguments("r40-decimal-boundary", 1e23)]
    [Arguments("r40-lower-decade", 97.4)]
    [Arguments("r40-upper-decade", 97.5)]
    [Arguments("r40-small", 1.11e-200)]
    [Arguments("r40-large", 1.11e200)]
    [Arguments("r40-too-small", 2.23e-308)]
    [Arguments("r40-too-large", 1e308)]
    [Arguments("r40-below-midpoint", 1.06)]
    [Arguments("r40-at-midpoint", 1.06)]
    [Arguments("r40-above-midpoint", 1.06)]
    public async Task Should_match_preferred_number_ties_extreme_decades_and_printed_values(string key, double input)
    {
        var value = key switch
        {
            "r40-below-midpoint" => Math.BitDecrement(Math.Sqrt(input)),
            "r40-at-midpoint" => Math.Sqrt(input),
            "r40-above-midpoint" => Math.BitIncrement(Math.Sqrt(input)),
            _ => input,
        };
        var native = await Read(key);
        var larger = ThreadToleranceR40.GetNearestStep(value, tiesGoUp: true);
        var smaller = ThreadToleranceR40.GetNearestStep(value, tiesGoUp: false);
        await Assert.That(larger).IsEqualTo(OptionalInt(native.GetProperty("up")));
        await Assert.That(smaller).IsEqualTo(OptionalInt(native.GetProperty("down")));
        var printed = larger is { } step ? ThreadToleranceR40.GetPrintedNumber(step) : null;
        var bits = printed is { } number ? BitConverter.DoubleToUInt64Bits(number).ToString("x16", CultureInfo.InvariantCulture) : null;
        await Assert.That(bits).IsEqualTo(native.GetProperty("display").GetString());
    }

    private static async Task MatchTolerance(string key, Func<double> calculate)
    {
        var native = await Read(key);
        if (native.TryGetProperty("value", out var value))
        {
            await Assert.That(calculate()).IsEqualTo(value.GetDouble());
            return;
        }
        var failure = await Assert.That(calculate).Throws<ArgumentOutOfRangeException>();
        var parameter = native.GetProperty("parameter").GetString() switch
        {
            "pitch" => "pitchMillimetres",
            "diameter" => "diameterMillimetres",
            "grade" => "grade",
            var other => throw new InvalidOperationException(other),
        };
        await Assert.That(failure!.ParamName).IsEqualTo(parameter);
    }

    private static int? OptionalInt(JsonElement element) => element.ValueKind == JsonValueKind.Null ? null : element.GetInt32();
    private static async Task<JsonElement> Read(string key) => (await SolidCoreReference.ReadRecord(Fixture, Override, key)).Record;
}
