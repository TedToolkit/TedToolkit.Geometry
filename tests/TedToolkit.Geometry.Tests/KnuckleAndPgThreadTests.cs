using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class KnuckleAndPgThreadTests
{
    private const string Fixture = "knuckle_and_pg_threads";
    private const string Override = "TEDTOOLKIT_KNUCKLE_AND_PG_THREADS_REFERENCE";

    [Test]
    public async Task Should_match_all_knuckle_sizes_and_the_two_aggregate_exclusions()
    {
        var native = await Read("rd-catalogue");
        var all = KnuckleThreadCatalogue.GetSizes();
        var aggregate = KnuckleThreadCatalogue.GetAggregateCatalogueSizes();
        await Assert.That(all.Length).IsEqualTo(64);
        await Assert.That(all.Length).IsEqualTo(native.GetArrayLength());
        await Assert.That(aggregate.Length).IsEqualTo(62);
        await Assert.That(KnuckleThreadCatalogue.GetSizes(KnuckleThreadSeries.One).Length).IsEqualTo(40);
        await Assert.That(KnuckleThreadCatalogue.GetSizes(KnuckleThreadSeries.Two).Length).IsEqualTo(24);
        for (var i = 0; i < all.Length; i++)
        {
            var size = all[i];
            var row = native[i];
            var note = size.ToString();
            await Assert.That(note).IsEqualTo(row.GetProperty("name").GetString());
            await Assert.That(size.DiameterMillimetres).IsEqualTo(row.GetProperty("diameter").GetUInt16());
            await Assert.That(size.ThreadsPerInch).IsEqualTo(row.GetProperty("tpi").GetByte());
            await Assert.That(KnuckleThreadCatalogue.TryParseSeries(row.GetProperty("series").GetString(), out var series)).IsTrue().Because(note);
            await Assert.That(size.Series).IsEqualTo(series);
            await Assert.That(KnuckleThreadCatalogue.GetRuns(series).Any(run => run.Contains(size.DiameterMillimetres))).IsTrue();
            await Assert.That(KnuckleThreadCatalogue.TryFind(size.DiameterMillimetres + 5e-10, size.ThreadsPerInch - 5e-10, out var numeric)).IsTrue().Because(note);
            await Assert.That(numeric).IsEqualTo(size);
            await Assert.That(KnuckleThreadCatalogue.TryParseDesignation(note, out var parsed)).IsTrue();
            await Assert.That(parsed).IsEqualTo(size);

            var basic = size.GetBasicDimensions();
            await MatchKnuckle(basic, row.GetProperty("basic"), note);
            await MatchStanding(basic.Standing, row.GetProperty("standing"));
            await Assert.That(basic.Standing).IsEqualTo(size.Standing);
            var drill = row.GetProperty("defaultDrill");
            var inAggregate = drill.ValueKind != JsonValueKind.Null;
            await Assert.That(size.IsInAggregateCatalogue).IsEqualTo(inAggregate).Because(note);
            await Assert.That(aggregate.Contains(size)).IsEqualTo(inAggregate);
            await Assert.That(size.TryGetDefaultTapDrill(out var actualDrill)).IsEqualTo(inAggregate);
            if (inAggregate)
                await Assert.That(actualDrill).IsEqualTo(drill.GetDouble());
            await Assert.That(row.GetProperty("classes").GetInt32()).IsEqualTo(0);
            await Assert.That(row.GetProperty("groove").GetProperty("refusal").GetString()).IsEqualTo(inAggregate ? "Invalid" : "NotFound");
        }
    }

    [Test]
    public async Task Should_match_all_pg_sizes_drills_and_both_portable_cutters()
    {
        var native = await Read("pg-catalogue");
        var sizes = PgThreadCatalogue.GetSizes();
        await Assert.That(sizes.Length).IsEqualTo(10);
        await Assert.That(sizes.Length).IsEqualTo(native.GetArrayLength());
        for (var i = 0; i < sizes.Length; i++)
        {
            var size = sizes[i];
            var row = native[i];
            var note = size.ToString();
            await Assert.That(note).IsEqualTo(row.GetProperty("name").GetString());
            await Assert.That(size.NumberTenths).IsEqualTo(row.GetProperty("number").GetUInt16());
            await Assert.That(size.DiameterTenths).IsEqualTo(row.GetProperty("diameterTenths").GetUInt16());
            await Assert.That(PgThreadCatalogue.TryFind(size.DiameterMillimetres + 5e-10, size.ThreadsPerInch - 5e-10, out var numeric)).IsTrue().Because(note);
            await Assert.That(numeric).IsEqualTo(size);
            await Assert.That(PgThreadCatalogue.TryParseDesignation(note, out var parsed)).IsTrue();
            await Assert.That(parsed).IsEqualTo(size);

            var b = size.GetBasicDimensions();
            double[] dimensions = [b.MajorDiameter, b.Pitch, b.ThreadsPerInch, b.ThreadDepth, b.PitchDiameter,
                b.MinorDiameter, b.CrestAndRootRadius, b.TapDrillDiameter];
            await SplineSpaceTests.Match(dimensions, ReadValues(row.GetProperty("basic")), note);
            await Assert.That(b.ThreadDepth).IsEqualTo(size.GetDepthHundredths() / 100.0);
            await Assert.That(b.TapDrillDiameter).IsEqualTo(row.GetProperty("defaultDrill").GetDouble());
            await MatchStanding(b.Standing, row.GetProperty("standing"));
            await Assert.That(b.Standing).IsEqualTo(size.Standing);
            await Assert.That(row.GetProperty("classes").GetInt32()).IsEqualTo(0);
            foreach (var side in Enum.GetValues<ThreadSideRecord>())
            {
                await Assert.That(ThreadGrooveOperations.TryGetPgGroove(note, side, out var groove, out var refusal)).IsTrue().Because(refusal?.Detail ?? note);
                await Assert.That(groove.Side).IsEqualTo(side);
                await Assert.That(ThreadGrooveConverter.ToRecord(ThreadGrooveConverter.ToKernel(groove))).IsEqualTo(groove);
                var restored = JsonSerializer.Deserialize<ThreadGrooveRecord>(JsonSerializer.Serialize(groove));
                await Assert.That(restored).IsEqualTo(groove);
                await MatchGroove(groove, row.GetProperty("grooves")[(int)side], note);
                await Assert.That(ThreadGrooveOperations.GetWidth(groove, b.PitchDiameter / 2)).IsEqualTo(b.Pitch / 2).Within(1e-12);
            }
        }
    }

    [Test]
    [Arguments("rd-case")]
    [Arguments("rd-multiply")]
    [Arguments("rd-diameter")]
    [Arguments("rd-wrong-pitch")]
    [Arguments("rd-outside")]
    [Arguments("rd-not-reduced")]
    [Arguments("rd-leading-zero")]
    [Arguments("rd-leading-zeros-invalid")]
    [Arguments("pg-number")]
    [Arguments("pg-comma")]
    [Arguments("pg-zero")]
    [Arguments("pg-unlisted")]
    [Arguments("pg-extra-decimal")]
    [Arguments("pg-extra-digit")]
    public async Task Should_match_accepted_and_refused_designation_forms(string key)
    {
        var native = await Read(key);
        var text = native.GetProperty("name").GetString();
        var expected = native.GetProperty("designation").GetString();
        string? designation = null;
        if (key.StartsWith("pg-", StringComparison.Ordinal))
        {
            if (PgThreadCatalogue.TryParseDesignation(text, out var pg))
                designation = pg.ToString();
            else
            {
                await Assert.That(ThreadGrooveOperations.TryGetPgGroove(text, ThreadSideRecord.External, out _, out var refusal)).IsFalse();
                await Assert.That(refusal!.Kind).IsEqualTo(ThreadGrooveRefusalKindRecord.NotFound);
            }
        }
        else if (KnuckleThreadCatalogue.TryParseDesignation(text, out var rd))
        {
            designation = rd.ToString();
        }
        await Assert.That(designation).IsEqualTo(expected);
    }

    [Test]
    [Arguments("rd-arbitrary")]
    [Arguments("rd-minor-zero")]
    [Arguments("rd-fine-after-root")]
    [Arguments("rd-zero-tpi")]
    [Arguments("rd-oversize")]
    public async Task Should_match_knuckle_basic_form_at_the_root_and_input_boundaries(string key)
    {
        var native = await Read(key);
        var d = native.GetProperty("diameter").GetDouble();
        var tpi = native.GetProperty("tpi").GetByte();
        var expected = native.GetProperty("basic");
        if (expected.ValueKind == JsonValueKind.Array)
            await MatchKnuckle(KnuckleThreadCatalogue.GetBasicDimensions(d, tpi), expected, key);
        else if (expected.TryGetProperty("range", out _))
            await Assert.That(() => KnuckleThreadCatalogue.GetBasicDimensions(d, tpi)).Throws<ArgumentOutOfRangeException>();
        else
            await Assert.That(() => KnuckleThreadCatalogue.GetBasicDimensions(d, tpi)).Throws<ArgumentException>();
    }

    private static Task MatchKnuckle(KnuckleThreadBasicDimensions b, JsonElement native, string note) => SplineSpaceTests.Match(
        [b.MajorDiameter, b.Pitch, b.ThreadsPerInch, b.PitchDiameter, b.ExternalMinorDiameter, b.InternalMinorDiameter, b.InternalMajorDiameter], ReadValues(native), note);

    private static async Task MatchStanding(ThreadCatalogueStanding actual, JsonElement native)
    {
        await Assert.That(actual.Sizes).IsEqualTo(ParseBasis(native.GetProperty("sizes")));
        await Assert.That(actual.Dimensions).IsEqualTo(ParseBasis(native.GetProperty("dimensions")));
        await Assert.That(actual.Sources).IsEqualTo(native.GetProperty("sources").GetString());
    }

    private static async Task MatchGroove(ThreadGrooveRecord groove, JsonElement native, string note)
    {
        var g = native.GetProperty("groove");
        await SplineSpaceTests.Match(
            [groove.NegativeFlankRadians, groove.PositiveFlankRadians, groove.CrestRadius, groove.CrestFlatWidth, groove.RootRadius, groove.EngagementDepth, groove.Pitch],
            [g.GetProperty("flank_lo").GetDouble(), g.GetProperty("flank_hi").GetDouble(), g.GetProperty("crest_r").GetDouble(),
                g.GetProperty("crest_flat").GetDouble(), g.GetProperty("root_r").GetDouble(), g.GetProperty("basic_depth").GetDouble(),
                g.GetProperty("pitch").GetDouble()], note);
        var section = ThreadGrooveOperations.CreateSection(groove, groove.CrestRadius);
        var expectedCorners = native.GetProperty("section");
        await Assert.That(section.Corners.Length).IsEqualTo(expectedCorners.GetArrayLength());
        for (var i = 0; i < section.Corners.Length; i++)
            await SplineSpaceTests.Match([section.Corners[i].X, section.Corners[i].Y], ReadValues(expectedCorners[i]), note);
        await Assert.That(section.AxialWidth).IsEqualTo(native.GetProperty("width").GetDouble()).Within(1e-12);
    }

    private static ThreadCatalogueBasis ParseBasis(JsonElement value) => value.GetString() switch
    {
        "InferredFromTheNumbers" => ThreadCatalogueBasis.InferredFromPublishedNumbers,
        "NoRuleATrueInput" => ThreadCatalogueBasis.SuppliedSizeList,
        _ => throw new InvalidDataException($"Unexpected catalogue basis {value.GetString()}."),
    };

    private static double[] ReadValues(JsonElement array) => array.EnumerateArray().Select(item => item.GetDouble()).ToArray();
    private static async Task<JsonElement> Read(string key) => (await SolidCoreReference.ReadRecord(Fixture, Override, key)).Record;
}
