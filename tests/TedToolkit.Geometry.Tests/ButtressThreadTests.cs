using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class ButtressThreadTests
{
    private const string Fixture = "buttress_threads";
    private const string Override = "TEDTOOLKIT_BUTTRESS_THREADS_REFERENCE";

    [Test]
    [Arguments(ButtressThreadSeries.Inch, "inch-plan", 237)]
    [Arguments(ButtressThreadSeries.Metric, "metric-plan", 174)]
    public async Task Should_match_each_catalogue_size_and_exposed_class_limit(ButtressThreadSeries series, string key, int count)
    {
        var actual = ButtressThreadCatalogue.GetSizes(series);
        var expected = await Read(key);
        await Assert.That(actual.Length).IsEqualTo(count);
        await Assert.That(actual.Length).IsEqualTo(expected.GetArrayLength());
        for (var index = 0; index < actual.Length; index++)
        {
            var size = actual[index];
            var row = expected[index];
            await MatchSize(size, row[0]);
            await Assert.That(size.Series).IsEqualTo(series);
            await Assert.That(ButtressThreadCatalogue.TryParseDesignation(size.ToString(), out var parsed)).IsTrue().Because(size.ToString());
            await Assert.That(parsed).IsEqualTo(size);
            var found = series == ButtressThreadSeries.Inch
                ? ButtressThreadCatalogue.TryFindInch(size.MajorDiameter, size.ThreadsPerInch!.Value.Value, out var byDimensions)
                : ButtressThreadCatalogue.TryFindMetric(size.MajorDiameter, size.MetricPitch!.Value.Millimetres, out byDimensions);
            await Assert.That(found).IsTrue().Because(size.ToString());
            await Assert.That(byDimensions).IsEqualTo(size);
            var limits = row[1];
            await Assert.That(size.AvailableClasses.Length * 2).IsEqualTo(limits.GetArrayLength());
            if (series == ButtressThreadSeries.Metric)
                continue;
            await MatchClassLimits((c, side) => size.GetClassLimits(c, side), limits, size.ToString());
        }
    }

    [Test]
    [Arguments(0)]
    [Arguments(1)]
    [Arguments(2)]
    [Arguments(3)]
    [Arguments(4)]
    [Arguments(5)]
    [Arguments(6)]
    [Arguments(7)]
    [Arguments(8)]
    public async Task Should_match_every_h28_table_and_formula_cell(int range)
    {
        var native = await Read($"range-{range}");
        var diameter = native.GetProperty("diameter").GetDouble();
        var upper = native.GetProperty("bounds")[1].GetInt32() / 16.0;
        await Assert.That(ButtressThreadCatalogue.TryGetInchRange(upper, out var atBoundary)).IsTrue();
        await Assert.That(atBoundary).IsEqualTo(range);
        await Assert.That(ButtressThreadCatalogue.TryGetInchRange(upper + 5e-10, out var insideSlack)).IsTrue();
        await Assert.That(insideSlack).IsEqualTo(range);
        if (range < 8)
        {
            await Assert.That(ButtressThreadCatalogue.TryGetInchRange(upper + 2e-9, out var nextRange)).IsTrue();
            await Assert.That(nextRange).IsEqualTo(range + 1);
        }
        await Assert.That(ButtressThreadGeometry.GetDiameterIncrement(range)).IsEqualTo(native.GetProperty("increment").GetInt32());
        foreach (var pitchRow in native.GetProperty("pitchRows").EnumerateArray())
        {
            await Assert.That(ButtressThreadTpi.TryFromQuarters(pitchRow.GetProperty("quarters").GetUInt16(), out var pitch)).IsTrue();
            await Assert.That(ButtressThreadGeometry.GetPitchIncrement(pitch)).IsEqualTo(pitchRow.GetProperty("increment").GetInt32());
            await Assert.That(ButtressThreadCatalogue.IsSuggested(diameter, pitch)).IsEqualTo(pitchRow.GetProperty("suggested").GetBoolean());
            foreach (var toleranceClass in ButtressThreadGeometry.Classes)
            {
                var cell = pitchRow.GetProperty("classes")[(int)toleranceClass - 1];
                var name = $"row {range}, {pitch} tpi, {toleranceClass}";
                await Assert.That(ButtressThreadGeometry.IsPrinted(toleranceClass, range, pitch)).IsEqualTo(cell.GetProperty("printed").GetBoolean()).Because(name);
                await Assert.That(ButtressThreadGeometry.PredictPitchTolerance(toleranceClass, range, pitch)).IsEqualTo(cell.GetProperty("formula").GetInt32()).Because(name);
                await MatchTolerances(ButtressThreadGeometry.GetInchTolerances(diameter, pitch.Value, toleranceClass), cell.GetProperty("tolerance"), name);
            }
        }
    }

    [Test]
    [Arguments("fraction-hyphen")]
    [Arguments("fraction-spaces")]
    [Arguments("decimal")]
    [Arguments("push")]
    [Arguments("pull")]
    [Arguments("quarter-tpi")]
    [Arguments("metric-spacing")]
    [Arguments("omitted-11")]
    [Arguments("held-out")]
    [Arguments("unknown-16")]
    [Arguments("off-list-tpi")]
    [Arguments("outside-size")]
    [Arguments("coarse-parse")]
    [Arguments("decimal-precision")]
    [Arguments("hyphen-pitch")]
    [Arguments("fraction-eighth")]
    public async Task Should_match_designation_parsing_and_off_list_classification(string key)
    {
        var native = await Read(key);
        var expected = native.GetProperty("result");
        var succeeds = ButtressThreadCatalogue.TryParseDesignation(native.GetProperty("designation").GetString(), out var actual);
        await Assert.That(succeeds).IsEqualTo(!expected.TryGetProperty("notFound", out _));
        if (succeeds)
            await MatchSize(actual, expected);
    }

    [Test]
    [Arguments("worked-example")]
    [Arguments("thin-wall")]
    [Arguments("coarse-both")]
    [Arguments("allowance-too-coarse")]
    [Arguments("range-below-slack")]
    [Arguments("range-outside-slack")]
    [Arguments("exact-preferred-tpi")]
    [Arguments("finer-basic")]
    public async Task Should_match_h28_worked_example_wall_choice_and_off_list_limits(string key)
    {
        var native = await Read(key);
        var diameter = native.GetProperty("diameter").GetDouble();
        var tpi = native.GetProperty("tpi").GetDouble();
        var wall = native.GetProperty("thin").GetBoolean() ? ButtressThreadWall.ThinTubing : ButtressThreadWall.Adequate;
        await MatchBasic(() => ButtressThreadGeometry.GetInchBasicDimensions(diameter, tpi), native.GetProperty("basic"), key);
        await MatchClassLimits((c, side) => ButtressThreadGeometry.GetInchClassLimits(diameter, tpi, c, side, wall), native.GetProperty("limits"), key);
    }

    [Test]
    [Arguments("metric-arbitrary")]
    [Arguments("metric-fine")]
    [Arguments("metric-coarse")]
    public async Task Should_match_continuous_metric_design_and_refuse_collapsed_basic_forms(string key)
    {
        var native = await Read(key);
        await MatchBasic(() => ButtressThreadGeometry.GetMetricBasicDimensions(native.GetProperty("diameter").GetDouble(),
            native.GetProperty("pitch").GetDouble()), native.GetProperty("basic"), key);
    }

    [Test]
    public async Task Should_keep_held_out_metric_sizes_out_of_the_catalogue_and_leave_class_limits_unavailable()
    {
        await Assert.That(TrapezoidalPitch.TryFromMicrometres(18000, out var disputedPitch)).IsTrue();
        foreach (ushort diameter in new ushort[] { 180, 185, 190, 195, 200 })
        {
            await Assert.That(ButtressThreadCatalogue.IsMetricRulePair(diameter, disputedPitch)).IsTrue();
            await Assert.That(ButtressThreadCatalogue.TryFindMetric(diameter, disputedPitch.Millimetres, out _)).IsFalse();
        }
        await Assert.That(ButtressThreadCatalogue.TryFindMetric(180, 28, out var listed)).IsTrue();
        await Assert.That(listed.AvailableClasses).IsEmpty();
        await Assert.That(() => listed.GetClassLimits(ButtressThreadClass.Class2, ThreadSide.Internal)).Throws<KeyNotFoundException>();
        await Assert.That(() => ButtressThreadGeometry.GetInchBasicDimensions(double.NaN, 4)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => ButtressThreadGeometry.GetInchTolerances(2, double.PositiveInfinity, ButtressThreadClass.Class2)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(ButtressThreadGeometry.GetPitchIncrement(ButtressThreadTpi.All[1])).IsEqualTo(432);
    }

    [Test]
    [Arguments("groove-shaft")]
    [Arguments("groove-hole")]
    [Arguments("groove-class-1")]
    [Arguments("groove-class-3")]
    [Arguments("groove-metric-shaft")]
    [Arguments("groove-metric-hole")]
    [Arguments("groove-metric-special")]
    [Arguments("groove-metric-no-class")]
    public async Task Should_match_portable_cutters_and_preserve_asymmetric_flank_order(string key)
    {
        var native = await Read(key);
        var d = native.GetProperty("diameter").GetDouble();
        var pitch = native.GetProperty("pitch").GetDouble();
        var toleranceClass = native.GetProperty("class").GetString();
        var side = native.GetProperty("internal").GetBoolean() ? ThreadSideRecord.Internal : ThreadSideRecord.External;
        ThreadGrooveRefusalRecord? refusal;
        ThreadGrooveRecord groove;
        bool gotGroove;
        if (native.GetProperty("metric").GetBoolean())
        {
            var request = new MetricButtressThreadGrooveRequestRecord(d, pitch, side, toleranceClass);
            var restored = JsonSerializer.Deserialize<MetricButtressThreadGrooveRequestRecord>(JsonSerializer.Serialize(request));
            await Assert.That(restored).IsEqualTo(request);
            gotGroove = ThreadGrooveOperations.TryGetMetricButtressGroove(restored, out groove, out refusal);
        }
        else
        {
            var request = new InchButtressThreadGrooveRequestRecord(d, pitch, side, toleranceClass);
            var restored = JsonSerializer.Deserialize<InchButtressThreadGrooveRequestRecord>(JsonSerializer.Serialize(request));
            await Assert.That(restored).IsEqualTo(request);
            gotGroove = ThreadGrooveOperations.TryGetInchButtressGroove(restored, out groove, out refusal);
        }
        var expected = native.GetProperty("result");
        if (expected.TryGetProperty("refusal", out var expectedRefusal))
        {
            await Assert.That(gotGroove).IsFalse();
            await Assert.That(refusal!.Kind.ToString()).IsEqualTo(expectedRefusal.GetString());
            return;
        }
        await Assert.That(gotGroove).IsTrue().Because(refusal?.Detail ?? key);
        await Assert.That(groove.Side).IsEqualTo(side);
        await Assert.That(groove).IsEqualTo(ThreadGrooveConverter.ToRecord(ThreadGrooveConverter.ToKernel(groove)));
        var fields = expected.GetProperty("groove");
        await SplineSpaceTests.Match(
            [groove.NegativeFlankRadians, groove.PositiveFlankRadians, groove.CrestRadius, groove.CrestFlatWidth, groove.RootRadius, groove.EngagementDepth, groove.Pitch],
            [fields.GetProperty("flank_lo").GetDouble(), fields.GetProperty("flank_hi").GetDouble(), fields.GetProperty("crest_r").GetDouble(),
                fields.GetProperty("crest_flat").GetDouble(), fields.GetProperty("root_r").GetDouble(), fields.GetProperty("basic_depth").GetDouble(),
                fields.GetProperty("pitch").GetDouble()], key);
        await Assert.That(groove.NegativeFlankRadians < groove.PositiveFlankRadians).IsEqualTo(side == ThreadSideRecord.External);
        var section = ThreadGrooveOperations.CreateSection(groove, groove.CrestRadius);
        var corners = expected.GetProperty("section");
        await Assert.That(section.Corners.Length).IsEqualTo(corners.GetArrayLength());
        for (var i = 0; i < section.Corners.Length; i++)
            await SplineSpaceTests.Match([section.Corners[i].X, section.Corners[i].Y], [corners[i][0].GetDouble(), corners[i][1].GetDouble()], $"{key} corner {i}");
        await Assert.That(section.AxialWidth).IsEqualTo(expected.GetProperty("width").GetDouble()).Within(1e-12);
    }

    private static async Task MatchSize(ButtressThreadSize size, JsonElement expected)
    {
        var name = expected.GetProperty("name").GetString();
        await Assert.That(size.ToString()).IsEqualTo(name);
        await Assert.That(size.Nominal).IsEqualTo(expected.GetProperty("nominal").GetString());
        await Assert.That(size.IsListed).IsEqualTo(expected.GetProperty("listed").GetBoolean());
        await Assert.That(size.MajorDiameter).IsEqualTo(expected.GetProperty("major").GetDouble());
        await Assert.That(size.InchTenThousandths).IsEqualTo(ReadUInt(expected.GetProperty("inchUnits")));
        await Assert.That(size.MetricPitch?.Micrometres).IsEqualTo(ReadUInt(expected.GetProperty("pitchUm")));
        await Assert.That((uint?)size.ThreadsPerInch?.Quarters).IsEqualTo(ReadUInt(expected.GetProperty("tpiQuarters")));
        await MatchBasic(size.GetBasicDimensions, expected.GetProperty("basic"), size.ToString());
    }

    private static async Task MatchBasic(Func<ButtressThreadBasicDimensions> evaluate, JsonElement expected, string note)
    {
        if (expected.ValueKind != JsonValueKind.Array)
        {
            await ExpectRefusal(evaluate, expected, note);
            return;
        }
        var b = evaluate();
        await MatchValues([b.MajorDiameter, b.Pitch, b.PitchDiameter, b.ExternalMinorDiameter,
            b.InternalMinorDiameter, b.InternalMajorDiameter, b.ThreadHeight], expected, note);
    }

    private static async Task MatchClassLimits(Func<ButtressThreadClass, ThreadSide, ButtressThreadClassLimits> evaluate, JsonElement expected, string note)
    {
        foreach (var toleranceClass in ButtressThreadGeometry.Classes)
        foreach (var side in Enum.GetValues<ThreadSide>())
        {
            var row = expected[((int)toleranceClass - 1) * 2 + (int)side];
            if (!row.TryGetProperty("diameters", out var six))
            {
                await ExpectRefusal(() => evaluate(toleranceClass, side), row, note);
                continue;
            }
            var fit = evaluate(toleranceClass, side);
            var d = fit.Diameters;
            await Assert.That(fit.Side).IsEqualTo(side);
            await Assert.That(d.GetIssue()).IsEqualTo(ThreadSizeLimitIssue.None);
            await MatchValues([d.Major.Minimum, d.Major.Maximum, d.Pitch.Minimum, d.Pitch.Maximum, d.Minor.Minimum, d.Minor.Maximum], six, note);
            await MatchTolerances(fit.Tolerances, row.GetProperty("tolerances"), note);
        }
    }

    private static async Task MatchTolerances(ButtressThreadTolerances tolerance, JsonElement native, string note)
    {
        await Assert.That((int)tolerance.Class).IsEqualTo(int.Parse(native.GetProperty("class").GetString()!, System.Globalization.CultureInfo.InvariantCulture));
        await Assert.That(tolerance.DiameterRange).IsEqualTo(native.GetProperty("range").GetInt32());
        await Assert.That(tolerance.Pitch.Quarters).IsEqualTo(native.GetProperty("tpiQuarters").GetUInt16());
        await MatchValues([tolerance.PitchDiameter, tolerance.Crest, tolerance.Allowance], native.GetProperty("values"), note);
        await Assert.That(tolerance.IsFromTable).IsEqualTo(native.GetProperty("provenance").GetString() == "Table").Because(note);
        await MatchOrigin(tolerance.PitchOrigin, native.GetProperty("pitchSource"), note);
        await MatchOrigin(tolerance.AllowanceOrigin, native.GetProperty("allowanceSource"), note);
    }

    private static async Task MatchOrigin(ButtressToleranceOrigin origin, JsonElement native, string note)
    {
        await Assert.That(origin.Source.ToString()).IsEqualTo(native.GetProperty("kind").GetString()).Because(note);
        await Assert.That(origin.IsSuggested).IsEqualTo(native.TryGetProperty("suggested", out var suggested) ? suggested.GetBoolean() : (bool?)null).Because(note);
        await Assert.That(origin.Cell.HasValue).IsEqualTo(native.TryGetProperty("cell", out var cell)).Because(note);
        if (origin.Cell is not { } actual)
            return;
        await Assert.That((int)actual.Class).IsEqualTo(int.Parse(cell[0].GetString()!, System.Globalization.CultureInfo.InvariantCulture));
        await Assert.That(actual.DiameterRange).IsEqualTo(cell[1].GetInt32());
        await Assert.That(actual.Pitch.Quarters).IsEqualTo(cell[2].GetUInt16());
        await Assert.That(actual.PrintedUnits).IsEqualTo(cell[3].GetInt32());
        await Assert.That(actual.FormulaUnits).IsEqualTo(cell[4].GetInt32());
        await Assert.That(actual.Reason).IsEqualTo(cell[6].GetString());
    }

    private static async Task MatchValues(double?[] actual, JsonElement expected, string note)
    {
        await Assert.That(actual.Length).IsEqualTo(expected.GetArrayLength());
        for (var i = 0; i < actual.Length; i++)
        {
            var item = expected[i];
            var description = $"{note}, value {i}";
            if (item.ValueKind == JsonValueKind.Null)
                await Assert.That(actual[i].HasValue).IsFalse().Because(description);
            else
                await Assert.That(actual[i].GetValueOrDefault()).IsEqualTo(item.GetDouble()).Within(1e-12).Because(description);
        }
    }

    private static async Task ExpectRefusal<T>(Func<T> evaluate, JsonElement expected, string note)
    {
        if (expected.TryGetProperty("range", out _))
            await Assert.That(evaluate).Throws<ArgumentOutOfRangeException>().Because(note);
        else
        {
            await Assert.That(expected.TryGetProperty("invalid", out _)).IsTrue().Because(note);
            await Assert.That(evaluate).Throws<ArgumentException>().Because(note);
        }
    }

    private static uint? ReadUInt(JsonElement element) => element.ValueKind == JsonValueKind.Null ? null : element.GetUInt32();

    private static async Task<JsonElement> Read(string key) => (await SolidCoreReference.ReadRecord(Fixture, Override, key)).Record;
}
