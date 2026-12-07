using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class HoseThreadTests
{
    private const string Fixture = "hose_coupling_threads";
    private const string Override = "TEDTOOLKIT_HOSE_COUPLING_THREADS_REFERENCE";

    [Test]
    [Arguments(HoseThreadSeries.Npsh, 10)]
    [Arguments(HoseThreadSeries.Nh, 13)]
    [Arguments(HoseThreadSeries.NhSpecial, 1)]
    public async Task Should_match_hose_catalogues_basic_profiles_and_printed_limits(HoseThreadSeries series, int count)
    {
        var rows = await Read(HoseThreadCatalogue.GetSymbol(series));
        var sizes = HoseThreadCatalogue.GetSizes(series);
        await Assert.That(sizes.Length).IsEqualTo(count);
        await Assert.That(sizes.Length).IsEqualTo(rows.GetArrayLength());
        for (var i = 0; i < sizes.Length; i++)
        {
            var size = sizes[i];
            var row = rows[i];
            var expected = row.GetProperty("basic");
            var note = size.ToString();
            await Assert.That(note).IsEqualTo(row.GetProperty("name").GetString());
            await Assert.That(size.Service.ToString()).IsEqualTo(row.GetProperty("service").GetString());
            await Assert.That(size.HoseSize.Sixteenths).IsEqualTo(expected.GetProperty("hose").GetUInt32());
            await Assert.That(size.ThreadsPerInchHalves).IsEqualTo(row.GetProperty("threadsPerInchHalves").GetUInt32());
            await Assert.That((double?)size.PipeSize?.Sixteenths).IsEqualTo(Number(row.GetProperty("pipe")));
            await Assert.That(HoseThreadCatalogue.TryParseDesignation(note, out var parsed)).IsTrue();
            await Assert.That(parsed).IsEqualTo(size);
            await Assert.That(HoseThreadCatalogue.TryFind(size.HoseSize.Inches, size.ThreadsPerInch, out var found)).IsTrue();
            await Assert.That(found).IsEqualTo(size);
            await Assert.That(size.HasHandbookLimits).IsEqualTo(row.GetProperty("classes").GetArrayLength() == 2);

            var form = size.GetBasicDimensions();
            await SplineSpaceTests.Match([form.ThreadsPerInch, form.Pitch, form.Height, form.Nipple.Major, form.Nipple.Pitch, form.Nipple.Minor],
                Numbers(expected.GetProperty("values")), note);
            await Assert.That(form.Allowance).IsEqualTo(Number(expected.GetProperty("allowance")));
            var coupling = expected.GetProperty("coupling");
            await Assert.That(form.Coupling.HasValue).IsEqualTo(coupling.ValueKind != JsonValueKind.Null);
            if (form.Coupling is { } profile)
                await SplineSpaceTests.Match([profile.Minor, profile.Pitch, profile.Major], Numbers(coupling), note);

            await MatchTolerances(size.GetTolerances, row.GetProperty("tolerances"), note);
            await MatchBothLimits(size.GetClassLimits, row.GetProperty("limits"), note);
        }
    }

    [Test]
    [Arguments("garden-nh")]
    [Arguments("chemical-nst")]
    [Arguments("navy-special")]
    [Arguments("pipe-mixed")]
    [Arguments("no-tpi")]
    [Arguments("over-max")]
    [Arguments("wrong-tpi")]
    [Arguments("nh-fire")]
    [Arguments("nh-garden")]
    public async Task Should_match_the_hose_size_and_pitch_designation_rules(string key)
    {
        var row = await Read(key);
        var found = HoseThreadCatalogue.TryParseDesignation(row.GetProperty("input").GetString(), out var size);
        await Assert.That(found ? size.ToString() : null).IsEqualTo(row.GetProperty("found").GetString());
    }

    [Test]
    [Arguments("custom-nh")]
    [Arguments("custom-zero")]
    [Arguments("coarse")]
    [Arguments("bad-pitch")]
    [Arguments("negative-allowance")]
    public async Task Should_match_custom_nh_dimensions_pitch_tolerances_and_invalid_parameters(string key)
    {
        var row = await Read(key);
        var parameters = Numbers(row.GetProperty("input"));
        await MatchTolerances(() => HoseThreadGeometry.GetTolerances(parameters[1], parameters[2]), row.GetProperty("tolerances"), key);
        await MatchBothLimits(side => HoseThreadGeometry.GetNhClassLimits(parameters[0], parameters[1], parameters[2], side), row.GetProperty("limits"), key);
    }

    [Test]
    [Arguments("custom-npsh-3")]
    [Arguments("custom-npsh-6")]
    [Arguments("custom-npsh-wrong-pitch")]
    [Arguments("custom-npsh-absent")]
    public async Task Should_match_npsh_limits_from_an_explicit_npt_size_and_allowance(string key)
    {
        var row = await Read(key);
        var pipe = new PipeNominalSize(row.GetProperty("size").GetUInt32());
        var allowance = row.GetProperty("allowance").GetDouble();
        await MatchBothLimits(side => HoseThreadGeometry.GetNpshClassLimits(pipe, allowance, side), row.GetProperty("limits"), key);
    }

    [Test]
    [Arguments("npsh-screw")]
    [Arguments("npsh-hole")]
    [Arguments("npsh-nipple")]
    [Arguments("npsh-coupling")]
    [Arguments("npsh-larger")]
    [Arguments("npsh-larger-class")]
    [Arguments("nh-not-aggregate")]
    public async Task Should_match_portable_npsh_cutters_and_aggregate_refusals(string key)
    {
        var native = await Read(key);
        var classJson = native.GetProperty("class");
        var toleranceClass = classJson.ValueKind == JsonValueKind.Null ? null : classJson.GetProperty("name").GetString();
        var side = native.GetProperty("internal").GetBoolean() ? ThreadSideRecord.Internal : ThreadSideRecord.External;
        var request = new HoseThreadGrooveRequestRecord(native.GetProperty("designation").GetString()!, side, toleranceClass);
        var restored = JsonSerializer.Deserialize<HoseThreadGrooveRequestRecord>(JsonSerializer.Serialize(request));
        await Assert.That(restored).IsEqualTo(request);
        var success = ThreadGrooveOperations.TryGetHoseGroove(restored, out var groove, out var refusal);
        var result = native.GetProperty("result");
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
        var g = result.GetProperty("groove");
        await SplineSpaceTests.Match([groove.NegativeFlankRadians, groove.PositiveFlankRadians, groove.CrestRadius,
            groove.CrestFlatWidth, groove.RootRadius, groove.EngagementDepth, groove.Pitch],
            [g.GetProperty("flank_lo").GetDouble(), g.GetProperty("flank_hi").GetDouble(), g.GetProperty("crest_r").GetDouble(),
                g.GetProperty("crest_flat").GetDouble(), g.GetProperty("root_r").GetDouble(), g.GetProperty("basic_depth").GetDouble(),
                g.GetProperty("pitch").GetDouble()], key);
        var section = ThreadGrooveOperations.CreateSection(groove, groove.CrestRadius);
        var corners = result.GetProperty("section");
        await Assert.That(section.Corners.Length).IsEqualTo(corners.GetArrayLength());
        for (var i = 0; i < section.Corners.Length; i++)
            await SplineSpaceTests.Match([section.Corners[i].X, section.Corners[i].Y], Numbers(corners[i]), $"{key} corner {i}");
        await Assert.That(section.AxialWidth).IsEqualTo(result.GetProperty("width").GetDouble()).Within(1e-12);
    }

    private static async Task MatchTolerances(Func<HoseThreadTolerances> evaluate, JsonElement native, string note)
    {
        if (!native.TryGetProperty("values", out var values))
        {
            await MatchRefusal(evaluate, native);
            return;
        }
        var t = evaluate();
        await SplineSpaceTests.Match([t.Allowance, t.PitchDiameter, t.NippleMajorAndCouplingMinor, t.LeadDeviation], Numbers(values), note);
        var angle = native.GetProperty("angle");
        await Assert.That(t.HalfAngleDeviationMinutes).IsEqualTo(60 * angle[0].GetInt32() + angle[1].GetInt32());
    }

    private static async Task MatchBothLimits(Func<ThreadSide, HoseThreadClassLimits> evaluate, JsonElement rows, string note)
    {
        foreach (var side in Enum.GetValues<ThreadSide>())
        {
            var native = rows[(int)side];
            if (!native.TryGetProperty("diameters", out var expected))
            {
                await MatchRefusal(() => evaluate(side), native);
                continue;
            }
            var fit = evaluate(side);
            var d = fit.Diameters;
            await Assert.That(fit.Side).IsEqualTo(side);
            await Assert.That(fit.Source.ToString()).IsEqualTo(native.GetProperty("provenance").GetString());
            await Assert.That(fit.Allowance).IsEqualTo(native.GetProperty("allowance").GetDouble());
            await Assert.That(fit.PitchTolerance).IsEqualTo(native.GetProperty("pitchTolerance").GetDouble());
            await Assert.That(d.GetIssue()).IsEqualTo(ThreadSizeLimitIssue.None);
            await SplineSpaceTests.Match([d.Major.Minimum!.Value, d.Major.Maximum!.Value, d.Pitch.Minimum!.Value, d.Pitch.Maximum!.Value,
                d.Minor.Minimum!.Value, d.Minor.Maximum!.Value], Numbers(expected), note);
            var correction = native.GetProperty("kept");
            await Assert.That(fit.Correction.HasValue).IsEqualTo(correction.ValueKind != JsonValueKind.Null);
            if (fit.Correction is { } c)
                await SplineSpaceTests.Match([c.Published, c.Calculated], Numbers(correction), note);
        }
    }

    private static async Task MatchRefusal<T>(Func<T> evaluate, JsonElement native)
    {
        if (native.TryGetProperty("notFound", out _))
            await Assert.That(evaluate).Throws<KeyNotFoundException>();
        else if (native.TryGetProperty("range", out _))
            await Assert.That(evaluate).Throws<ArgumentOutOfRangeException>();
        else if (native.TryGetProperty("arithmetic", out _))
            await Assert.That(evaluate).Throws<ArithmeticException>();
        else
        {
            await Assert.That(native.TryGetProperty("invalid", out _)).IsTrue();
            await Assert.That(evaluate).Throws<ArgumentException>();
        }
    }

    private static double[] Numbers(JsonElement element) => element.EnumerateArray().Select(value => value.GetDouble()).ToArray();
    private static double? Number(JsonElement element) => element.ValueKind == JsonValueKind.Null ? null : element.GetDouble();
    private static async Task<JsonElement> Read(string key) => (await SolidCoreReference.ReadRecord(Fixture, Override, key)).Record;
}
