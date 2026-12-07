using System.Text.Json;

namespace TedToolkit.Geometry.Tests;

internal sealed class IsoMetricThreadLimitsTests
{
    private const string Fixture = "iso_metric_thread_limits";
    private const string Override = "TEDTOOLKIT_ISO_METRIC_THREAD_LIMITS_REFERENCE";

    private static readonly ThreadSide[] Sides = [ThreadSide.Internal, ThreadSide.External];

    [Test]
    [Arguments(20)]
    [Arguments(25)]
    [Arguments(30)]
    [Arguments(35)]
    [Arguments(40)]
    [Arguments(45)]
    [Arguments(50)]
    [Arguments(60)]
    [Arguments(70)]
    [Arguments(75)]
    [Arguments(80)]
    [Arguments(100)]
    [Arguments(125)]
    [Arguments(150)]
    [Arguments(175)]
    [Arguments(200)]
    [Arguments(250)]
    [Arguments(300)]
    [Arguments(350)]
    [Arguments(400)]
    [Arguments(450)]
    [Arguments(500)]
    [Arguments(550)]
    [Arguments(600)]
    [Arguments(800)]
    public async Task Should_match_the_deviation_and_crest_tables_at_every_tabulated_pitch(int hundredths)
    {
        var pitch = hundredths / 100.0;
        var native = await Read($"pitch-{hundredths}");
        foreach (var entry in native.GetProperty("deviations").EnumerateArray())
            await MatchDeviation(pitch, entry);
        var crest = native.GetProperty("crest");
        for (var side = 0; side < Sides.Length; side++)
        {
            for (var grade = 3; grade <= 9; grade++)
            {
                var managed = IsoMetricThreadTolerance.GetTabulatedCrestTolerance(pitch, Sides[side], grade);
                await Assert.That(managed).IsEqualTo(OptionalDouble(crest[side][grade - 3])).Because($"{pitch} {Sides[side]} {grade}");
            }
        }
        await Assert.That(IsoMetricThreadTolerance.GetTabulatedCrestTolerance(pitch + .001, ThreadSide.External, 6)).IsNull();
    }

    [Test]
    public async Task Should_match_off_table_deviation_rules_and_the_decimal_pitch_boundary()
    {
        var native = await Read("off-table-deviations");
        foreach (var entry in native.EnumerateArray())
            await MatchDeviation(entry.GetProperty("pitch").GetDouble(), entry);
    }

    [Test]
    [Arguments(140)]
    [Arguments(280)]
    [Arguments(560)]
    [Arguments(1120)]
    [Arguments(2240)]
    [Arguments(4500)]
    [Arguments(9000)]
    [Arguments(18000)]
    [Arguments(35500)]
    public async Task Should_match_pitch_cells_empty_slots_and_supporting_evidence_in_every_diameter_band(int upperHundredths)
    {
        var native = await Read($"band-{upperHundredths}");
        var upper = native.GetProperty("upper").GetDouble();
        var inside = Math.BitIncrement(native.GetProperty("lower").GetDouble());
        foreach (var row in native.GetProperty("rows").EnumerateArray())
        {
            var pitch = row.GetProperty("pitch").GetDouble();
            var entries = row.GetProperty("sides");
            for (var side = 0; side < Sides.Length; side++)
            {
                for (var grade = 3; grade <= 9; grade++)
                {
                    var actual = IsoMetricThreadTolerance.GetTabulatedPitchTolerance(upper, pitch, Sides[side], grade);
                    var expected = entries[side][grade - 3];
                    var description = $"{upper} {pitch} {Sides[side]} {grade}";
                    await Assert.That(actual.HasValue).IsEqualTo(expected.ValueKind != JsonValueKind.Null).Because(description);
                    await Assert.That(IsoMetricThreadTolerance.GetTabulatedPitchTolerance(inside, pitch, Sides[side], grade)).IsEqualTo(actual)
                        .Because(description);
                    if (actual is { } cell)
                    {
                        await Assert.That(cell.ToleranceMicrometres).IsEqualTo(expected.GetProperty("value").GetDouble());
                        await Assert.That((IsoMetricThreadToleranceStanding?)cell.Standing).IsEqualTo(Standing(expected.GetProperty("standing")));
                        await Assert.That(cell.Correction).IsEqualTo(Correction(expected.GetProperty("restored")));
                    }
                }
            }
        }
    }

    [Test]
    [Arguments("m-standard")]
    [Arguments("m-pooled-pitch")]
    [Arguments("m-row-step-down")]
    [Arguments("m-row-step-up")]
    [Arguments("m-mixed-source")]
    [Arguments("m-missing-pitch-band")]
    [Arguments("m-blank-cell")]
    [Arguments("m-restored-external")]
    [Arguments("m-restored-internal")]
    [Arguments("mj-small")]
    [Arguments("mj-large")]
    [Arguments("mj-invalid-size")]
    [Arguments("last-bound")]
    [Arguments("out-of-range")]
    [Arguments("coarse-pitch")]
    public async Task Should_match_metric_class_limits_with_table_formula_and_missing_ingredients(string fixture)
    {
        var native = await Read(fixture);
        var form = native.GetProperty("form").GetString() == "M" ? MetricThreadForm.M : MetricThreadForm.Mj;
        var majorDiameter = native.GetProperty("diameter").GetDouble();
        var pitch = native.GetProperty("pitch").GetDouble();
        foreach (var entry in native.GetProperty("classes").EnumerateArray())
        {
            var spelling = entry.GetProperty("class").GetString();
            await Assert.That(MetricThreadToleranceClass.TryParse(spelling.AsSpan(), out var toleranceClass)).IsTrue();
            var result = entry.GetProperty("result");
            MetricThreadClassLimits Calculate() => MetricThreadGeometry.GetClassLimits(form, majorDiameter, pitch, toleranceClass);
            if (result.TryGetProperty("kind", out _))
            {
                await MatchFailure(result, () => _ = Calculate());
                continue;
            }

            var limits = Calculate();
            await Assert.That(limits.ToleranceClass).IsEqualTo(toleranceClass);
            var side = result.GetProperty("side").GetString() == "internal" ? ThreadSide.Internal : ThreadSide.External;
            await Assert.That(limits.ToleranceClass.Side).IsEqualTo(side);
            await Assert.That(limits.DeviationMicrometres).IsEqualTo(result.GetProperty("deviation").GetDouble());
            await Assert.That(limits.PitchToleranceMicrometres).IsEqualTo(result.GetProperty("pitchTolerance").GetDouble());
            await Assert.That(limits.CrestToleranceMicrometres).IsEqualTo(result.GetProperty("crestTolerance").GetDouble());
            var source = result.GetProperty("source").GetString() == "Tables" ? MetricThreadToleranceSource.Table : MetricThreadToleranceSource.Formula;
            await Assert.That(limits.Source).IsEqualTo(source);
            await Assert.That(limits.Standing).IsEqualTo(Standing(result.GetProperty("standing")));
            await Assert.That(limits.Correction).IsEqualTo(Correction(result.GetProperty("restored")));
            var bounds = result.GetProperty("limits");
            await Assert.That(limits.Diameters).IsEqualTo(new ThreadSizeLimits(
                new(OptionalDouble(bounds[1]), OptionalDouble(bounds[0])),
                new(OptionalDouble(bounds[3]), OptionalDouble(bounds[2])),
                new(OptionalDouble(bounds[5]), OptionalDouble(bounds[4])))).Because($"{fixture} {spelling}");
        }
    }

    [Test]
    public async Task Should_match_class_spellings_and_the_order_of_the_standard_classes()
    {
        var spellings = await Read("class-spellings");
        foreach (var entry in spellings.EnumerateArray())
        {
            var text = entry[0].GetString();
            var expected = entry[1].GetString();
            var parsed = MetricThreadToleranceClass.TryParse(text.AsSpan(), out var toleranceClass);
            await Assert.That(parsed).IsEqualTo(expected is not null).Because(text ?? "empty class");
            if (parsed)
                await Assert.That(toleranceClass.ToString()).IsEqualTo(expected);
        }
        var native = await Read("m-standard");
        var names = native.GetProperty("classes").EnumerateArray().Select(entry => entry.GetProperty("class").GetString()).ToArray();
        var managed = MetricThreadToleranceClass.All.ToArray().Select(toleranceClass => toleranceClass.ToString()).ToArray();
        await Assert.That(managed.SequenceEqual(names)).IsTrue();
        await Assert.That(MetricThreadToleranceClass.Recommended.Length).IsEqualTo(27);
        await Assert.That(MetricThreadToleranceClass.MjClasses.Length).IsEqualTo(3);
    }

    private static async Task MatchDeviation(double pitch, JsonElement entry)
    {
        var position = entry.GetProperty("letter").GetString() switch
        {
            "G" => IsoMetricThreadPosition.InternalG, "H" => IsoMetricThreadPosition.InternalH, "e" => IsoMetricThreadPosition.ExternalE,
            "f" => IsoMetricThreadPosition.ExternalF, "g" => IsoMetricThreadPosition.ExternalG, _ => IsoMetricThreadPosition.ExternalH,
        };
        await Assert.That(IsoMetricThreadTolerance.GetTabulatedFundamentalDeviation(pitch, position))
            .IsEqualTo(OptionalDouble(entry.GetProperty("table"))).Because($"{pitch} {position}");
        var formula = entry.GetProperty("formula");
        double Calculate() => IsoMetricThreadTolerance.GetFundamentalDeviation(pitch, position);
        if (formula.TryGetProperty("value", out var expected))
            await Assert.That(Calculate()).IsEqualTo(expected.GetDouble()).Because($"{pitch} {position}");
        else
            await MatchFailure(formula, () => _ = Calculate());
    }

    private static async Task MatchFailure(JsonElement failure, Action calculate)
    {
        var what = failure.GetProperty("what").GetString()!;
        switch (failure.GetProperty("kind").GetString())
        {
            case "range":
                var error = await Assert.That(calculate).Throws<ArgumentOutOfRangeException>();
                var parameter = error!.ParamName switch
                {
                    "majorDiameter" or "diameterMillimetres" => "diameter",
                    "pitchMillimetres" => "pitch",
                    var actual => actual,
                };
                await Assert.That(parameter).IsEqualTo(what);
                break;
            case "missing" when what.StartsWith("grade of that tolerance", StringComparison.Ordinal):
                var unavailableGrade = await Assert.That(calculate).Throws<ArgumentOutOfRangeException>();
                await Assert.That(unavailableGrade!.ParamName).IsEqualTo("grade");
                break;
            case "missing":
                await Assert.That(calculate).Throws<InvalidOperationException>();
                break;
            case "invalid":
                await Assert.That(calculate).Throws<ArgumentException>();
                break;
            default:
                throw new InvalidOperationException(what);
        }
    }

    private static double? OptionalDouble(JsonElement value) => value.ValueKind == JsonValueKind.Null ? null : value.GetDouble();

    private static IsoMetricThreadToleranceStanding? Standing(JsonElement value) => value.GetString() switch
    {
        "standard" => IsoMetricThreadToleranceStanding.Standard,
        "two publishers: pitch diameter tolerance" => IsoMetricThreadToleranceStanding.TwoPublishers,
        "reference page: pitch diameter tolerance" => IsoMetricThreadToleranceStanding.ReferencePage,
        null => null,
        var other => throw new InvalidOperationException(other),
    };

    private static IsoMetricThreadToleranceCorrection? Correction(JsonElement value) =>
        value.ValueKind == JsonValueKind.Null ? null : new(value[0].GetDouble(), value[1].GetDouble());

    private static async Task<JsonElement> Read(string key) => (await SolidCoreReference.ReadRecord(Fixture, Override, key)).Record;
}
