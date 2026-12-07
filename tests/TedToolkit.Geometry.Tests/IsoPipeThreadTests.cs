using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class IsoPipeThreadTests
{
    private const string Fixture = "iso_pipe_threads";
    private const string Override = "TEDTOOLKIT_ISO_PIPE_THREADS_REFERENCE";

    [Test]
    [Arguments(IsoPipeThreadSeries.G, 24)]
    [Arguments(IsoPipeThreadSeries.R, 15)]
    [Arguments(IsoPipeThreadSeries.Rc, 15)]
    [Arguments(IsoPipeThreadSeries.Rp, 15)]
    public async Task Should_match_every_size_class_limit_and_taper_gauge(IsoPipeThreadSeries series, int count)
    {
        var rows = await Read(series.ToString());
        var sizes = IsoPipeThreadCatalogue.GetSizes(series);
        await Assert.That(sizes.Length).IsEqualTo(count);
        await Assert.That(sizes.Length).IsEqualTo(rows.GetArrayLength());
        for (var i = 0; i < sizes.Length; i++)
        {
            var size = sizes[i];
            var row = rows[i];
            var note = size.ToString();
            await Assert.That(note).IsEqualTo(row.GetProperty("name").GetString());
            await Assert.That(size.NominalSize.Sixteenths).IsEqualTo(row.GetProperty("size").GetUInt32());
            await Assert.That(IsoPipeThreadCatalogue.TryParseDesignation(note, out var parsed)).IsTrue();
            await Assert.That(parsed).IsEqualTo(size);
            await Assert.That(PipeNominalSize.TryParse(size.NominalSize.Format(hyphenated: true), out var nominal)).IsTrue();
            await Assert.That(nominal).IsEqualTo(size.NominalSize);
            await Assert.That(size.AvailableClasses.Select(IsoPipeThreadGeometry.GetClassName).SequenceEqual(
                row.GetProperty("classes").EnumerateArray().Select(value => value.GetString()))).IsTrue();
            await MatchBasic(size.GetBasicDimensions(), row.GetProperty("basic"), note);
            foreach (var toleranceClass in Enum.GetValues<IsoPipeThreadClass>())
                await MatchLimits(() => size.GetClassLimits(toleranceClass), row.GetProperty("limits")[(int)toleranceClass], note);

            if (size.IsTapered)
                await MatchGauge(size.GetGauge(), row.GetProperty("gauge")[series == IsoPipeThreadSeries.R ? 0 : 1], note);
            else
                await Assert.That(size.GetGauge).Throws<ArgumentException>();
        }
    }

    [Test]
    [Arguments("g-no-space")]
    [Arguments("g-case")]
    [Arguments("rc-case")]
    [Arguments("rp-spaces")]
    [Arguments("rp-hyphen")]
    [Arguments("g-unreduced")]
    [Arguments("g-external-class-in-designation")]
    [Arguments("r-g-only")]
    [Arguments("g-only")]
    [Arguments("g-max")]
    [Arguments("g-unlisted")]
    public async Task Should_match_designation_spelling_and_catalogue_exclusions(string key)
    {
        var row = await Read(key);
        var input = row.GetProperty("designation").GetString();
        var expected = row.GetProperty("found").GetString();
        var found = IsoPipeThreadCatalogue.TryParseDesignation(input, out var size);
        await Assert.That(found ? size.ToString() : null).IsEqualTo(expected);
    }

    [Test]
    [Arguments(0)]
    [Arguments(1)]
    [Arguments(8)]
    [Arguments(10)]
    [Arguments(96)]
    [Arguments(97)]
    public async Task Should_match_numeric_gauge_and_basic_size_domains(int units)
    {
        var row = await Read($"numeric-{units}");
        var size = new PipeNominalSize(row.GetProperty("size").GetUInt32());
        var basic = row.GetProperty("basic");
        if (basic.TryGetProperty("notFound", out _))
            await Assert.That(() => IsoPipeThreadGeometry.GetBasicDimensions(size)).Throws<KeyNotFoundException>();
        else
            await MatchBasic(IsoPipeThreadGeometry.GetBasicDimensions(size), basic, units.ToString(System.Globalization.CultureInfo.InvariantCulture));
        var turns = row.GetProperty("quarterTurns");
        if (turns.ValueKind == JsonValueKind.Number)
            await Assert.That(IsoPipeThreadGeometry.GetInternalGaugeTolerance(size).Quarters).IsEqualTo(turns.GetByte());
        else
            await Assert.That(() => IsoPipeThreadGeometry.GetInternalGaugeTolerance(size)).Throws<KeyNotFoundException>();
    }

    [Test]
    [Arguments("groove-g-basic-screw")]
    [Arguments("groove-g-basic-hole")]
    [Arguments("groove-g-class-a")]
    [Arguments("groove-g-class-b")]
    [Arguments("groove-g-class-internal")]
    [Arguments("groove-r")]
    [Arguments("groove-rc")]
    [Arguments("groove-rp")]
    [Arguments("groove-r-class")]
    [Arguments("groove-r-wrong-side")]
    [Arguments("groove-rc-wrong-side")]
    [Arguments("groove-g-wrong-class-side")]
    public async Task Should_match_parallel_and_tapered_cutters_and_supported_class_sides(string key)
    {
        var row = await Read(key);
        var side = row.GetProperty("internal").GetBoolean() ? ThreadSideRecord.Internal : ThreadSideRecord.External;
        var nativeClass = row.GetProperty("class");
        var toleranceClass = nativeClass.ValueKind == JsonValueKind.Null ? null : nativeClass.GetProperty("name").GetString();
        var request = new IsoPipeThreadGrooveRequestRecord(row.GetProperty("designation").GetString()!, side, toleranceClass);
        var restored = JsonSerializer.Deserialize<IsoPipeThreadGrooveRequestRecord>(JsonSerializer.Serialize(request));
        await Assert.That(restored).IsEqualTo(request);
        var success = ThreadGrooveOperations.TryGetIsoPipeGroove(restored, out var groove, out var refusal);
        var result = row.GetProperty("result");
        if (result.TryGetProperty("refusal", out var reason))
        {
            await Assert.That(success).IsFalse();
            await Assert.That(groove).IsEqualTo(default(ThreadGrooveRecord));
            await Assert.That(refusal!.Kind.ToString()).IsEqualTo(reason.GetString());
            return;
        }
        await Assert.That(success).IsTrue().Because(refusal?.Detail ?? key);
        await Assert.That(groove.Side).IsEqualTo(side);
        await Assert.That(ThreadGrooveConverter.ToRecord(ThreadGrooveConverter.ToKernel(groove))).IsEqualTo(groove);
        var native = result.GetProperty("groove");
        await SplineSpaceTests.Match([groove.NegativeFlankRadians, groove.PositiveFlankRadians, groove.CrestRadius,
            groove.CrestFlatWidth, groove.RootRadius, groove.EngagementDepth, groove.Pitch],
            [native.GetProperty("flank_lo").GetDouble(), native.GetProperty("flank_hi").GetDouble(), native.GetProperty("crest_r").GetDouble(),
                native.GetProperty("crest_flat").GetDouble(), native.GetProperty("root_r").GetDouble(), native.GetProperty("basic_depth").GetDouble(),
                native.GetProperty("pitch").GetDouble()], key);
        await Assert.That(groove.TaperOnDiameter).IsEqualTo(ReadOptional(native.GetProperty("taper")));
        await Assert.That(groove.GaugeLength).IsEqualTo(ReadOptional(native.GetProperty("gauge_length")));
        await Assert.That(groove.ThreadLength).IsEqualTo(ReadOptional(native.GetProperty("thread_length")));
        var section = ThreadGrooveOperations.CreateSection(groove, groove.CrestRadius);
        var corners = result.GetProperty("section");
        await Assert.That(section.Corners.Length).IsEqualTo(corners.GetArrayLength());
        for (var i = 0; i < section.Corners.Length; i++)
            await SplineSpaceTests.Match([section.Corners[i].X, section.Corners[i].Y], ReadValues(corners[i]), $"{key} corner {i}");
        await Assert.That(section.AxialWidth).IsEqualTo(result.GetProperty("width").GetDouble()).Within(1e-12);
    }

    private static async Task MatchBasic(IsoPipeThreadBasicDimensions b, JsonElement native, string note)
    {
        await Assert.That(b.ThreadsPerInch).IsEqualTo(native.GetProperty("tpi").GetInt32());
        await SplineSpaceTests.Match([b.Pitch, b.ExactPitch, b.Height, b.MajorDiameter, b.PitchDiameter, b.MinorDiameter], ReadValues(native.GetProperty("values")), note);
    }

    private static async Task MatchLimits(Func<IsoPipeThreadClassLimits> evaluate, JsonElement expected, string note)
    {
        if (expected.TryGetProperty("notFound", out _))
        {
            await Assert.That(evaluate).Throws<KeyNotFoundException>();
            return;
        }
        if (expected.TryGetProperty("invalid", out _))
        {
            await Assert.That(evaluate).Throws<ArgumentException>();
            return;
        }
        var actual = evaluate();
        await Assert.That(actual.Class).IsEqualTo(Enum.Parse<IsoPipeThreadClass>(expected.GetProperty("class").GetString()!, ignoreCase: true));
        await Assert.That(actual.Side == ThreadSide.Internal).IsEqualTo(expected.GetProperty("internal").GetBoolean());
        await Assert.That(actual.DiametralTolerance).IsEqualTo(ReadOptional(expected.GetProperty("tolerance")));
        await Assert.That(actual.UsesPublishedPitchException).IsEqualTo(expected.GetProperty("kept").GetArrayLength() == 1);
        await Assert.That(actual.Diameters.GetIssue()).IsEqualTo(ThreadSizeLimitIssue.None);
        var d = actual.Diameters;
        double?[] limits = [d.Major.Minimum, d.Major.Maximum, d.Pitch.Minimum, d.Pitch.Maximum, d.Minor.Minimum, d.Minor.Maximum];
        var diameters = expected.GetProperty("diameters");
        for (var i = 0; i < limits.Length; i++)
            await Assert.That(limits[i]).IsEqualTo(ReadOptional(diameters[i])).Because($"{note}, diameter {i}");
    }

    private static async Task MatchGauge(IsoPipeThreadGauge gauge, JsonElement expected, string note)
    {
        await Assert.That(gauge.Side == ThreadSide.Internal).IsEqualTo(expected.GetProperty("internal").GetBoolean());
        await MatchBasic(gauge.GaugeDiameters, expected.GetProperty("diameters"), note);
        await Assert.That(gauge.Tolerance.Quarters).IsEqualTo(expected.GetProperty("toleranceQuarterTurns").GetByte());
        await Assert.That(gauge.ToleranceMillimetres).IsEqualTo(expected.GetProperty("toleranceMm").GetDouble());
        await Assert.That((double?)gauge.FittingAllowance?.Quarters).IsEqualTo(ReadOptional(expected.GetProperty("allowanceQuarterTurns")));
        await Assert.That(gauge.FittingAllowanceMillimetres).IsEqualTo(ReadOptional(expected.GetProperty("allowanceMm")));
        await Assert.That(gauge.GaugePlaneBehindFace).IsEqualTo(ReadOptional(expected.GetProperty("behindFace")));
        var length = expected.GetProperty("length");
        var useful = expected.GetProperty("useful");
        await Assert.That(gauge.Length.HasValue).IsEqualTo(length.ValueKind != JsonValueKind.Null);
        await Assert.That(gauge.UsefulThreadLengths.HasValue).IsEqualTo(useful.ValueKind != JsonValueKind.Null);
        if (gauge.Length is { } ext)
            await SplineSpaceTests.Match([ext.Nominal, ext.Minimum, ext.Maximum], ReadValues(length), note);
        if (gauge.UsefulThreadLengths is { } thread)
            await SplineSpaceTests.Match([thread.AtNominalGauge, thread.AtShortestGauge, thread.AtLongestGauge], ReadValues(useful), note);
    }

    private static double? ReadOptional(JsonElement element) => element.ValueKind == JsonValueKind.Null ? null : element.GetDouble();
    private static double[] ReadValues(JsonElement element) => element.EnumerateArray().Select(item => item.GetDouble()).ToArray();
    private static async Task<JsonElement> Read(string key) => (await SolidCoreReference.ReadRecord(Fixture, Override, key)).Record;
}
