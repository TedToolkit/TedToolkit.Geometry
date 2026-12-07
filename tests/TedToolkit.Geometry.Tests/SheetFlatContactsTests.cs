using System.Text.Json;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class SheetFlatContactsTests
{
    [Test]
    [Arguments("slit-at-last-corner")]
    [Arguments("slit-at-first-corner")]
    [Arguments("slit-rotated-placement")]
    [Arguments("slit-missing-corner")]
    [Arguments("slit-degenerate-end")]
    [Arguments("slit-past-last-corner")]
    [Arguments("slit-zero-depth")]
    [Arguments("slit-on-end-tolerance")]
    public async Task Should_match_the_pinned_zero_width_flat_tear(string key)
    {
        var input = await ReadCase(key);
        var anchor = input.GetProperty("anchor");
        var placement = input.GetProperty("place");
        var expected = input.GetProperty("result");
        var success = SheetDevelopmentOperations.TryGetTearSlit(ReadPoint(input.GetProperty("from")),
            ReadPoint(input.GetProperty("toward")), input.GetProperty("depth").GetDouble(),
            new(anchor.GetProperty("panel").GetInt32(), ReadPoint(anchor.GetProperty("origin")), ReadPoint(anchor.GetProperty("direction"))),
            input.GetProperty("along").GetDouble(), ReadLoop(input.GetProperty("outline")),
            new(placement[0].GetDouble(), placement[1].GetDouble(), new(placement[2].GetDouble(), placement[3].GetDouble())), out var slit);
        await Assert.That(success).IsEqualTo(expected.ValueKind != JsonValueKind.Null).Because(key);
        if (slit is null)
            return;
        await CheckPoint(slit.Start, expected[0]);
        await CheckPoint(slit.End, expected[1]);
    }

    [Test]
    [Arguments("upper-overlap")]
    [Arguments("lower-overlap")]
    [Arguments("shared-along")]
    [Arguments("shared-across")]
    [Arguments("degenerate-bend")]
    [Arguments("circular-overlap")]
    [Arguments("cubic-extremum")]
    public async Task Should_match_flat_bend_contact_and_boundary_reach(string key)
    {
        var input = await ReadCase(key);
        var first = ReadRegion(input.GetProperty("first"));
        var second = ReadRegion(input.GetProperty("second"));
        var common = input.GetProperty("common").EnumerateArray().Select(ReadRegion).ToArray();
        var bend = ReadBend(input.GetProperty("bend"), first);
        var other = ReadBend(input.GetProperty("other"), second);
        var expected = input.GetProperty("result");
        await CheckPoint(SheetDevelopmentOperations.GetFlatBendCenter(bend), expected.GetProperty("center"));
        await Assert.That(SheetDevelopmentOperations.FlatBendDirectionsCross(bend, other)).IsEqualTo(expected.GetProperty("crosses").GetBoolean());
        var rule = expected.GetProperty("overlap");
        var overlaps = SheetDevelopmentOperations.TryMeasureFlatOverlap(first, common, bend, out var overlap);
        await Assert.That(overlaps).IsEqualTo(rule.ValueKind != JsonValueKind.Null).Because(key);
        if (overlaps)
        {
            await Assert.That(overlap.Overrun).IsEqualTo(rule[0].GetDouble()).Within(1e-8);
            await Assert.That(overlap.Overlap).IsEqualTo(rule[1].GetDouble()).Within(1e-8);
        }
        rule = expected.GetProperty("shared");
        var shares = SheetDevelopmentOperations.TryMeasureSharedFlatEdges(first, second, bend, out var shared);
        await Assert.That(shares).IsEqualTo(rule.ValueKind != JsonValueKind.Null).Because(key);
        if (shares)
        {
            await Assert.That(shared.Along).IsEqualTo(rule[0].GetDouble()).Within(1e-9);
            await Assert.That(shared.Across).IsEqualTo(rule[1].GetDouble()).Within(1e-9);
        }
    }

    private static async Task<JsonElement> ReadCase(string key) =>
        (await SolidCoreReference.ReadRecord("sheet_flat_contacts", "TEDTOOLKIT_SHEET_FLAT_CONTACTS_REFERENCE", key)).Record;

    private static DevelopedSheetBendRecord ReadBend(JsonElement value, PlanarProfileRegionRecord region)
    {
        var near = value.GetProperty("near");
        var far = value.GetProperty("far");
        return new(0, 0, 1, region, new(ReadPoint(near[0]), ReadPoint(near[1])), new(ReadPoint(far[0]), ReadPoint(far[1])));
    }

    private static PlanarProfileRegionRecord ReadRegion(JsonElement value) =>
        new(ReadLoop(value.GetProperty("outer")), [.. value.GetProperty("holes").EnumerateArray().Select(ReadLoop)]);

    private static PlanarProfileLoopRecord ReadLoop(JsonElement value) => new([.. value.EnumerateArray().Select(ReadSegment)]);

    private static ProfileSegmentRecord ReadSegment(JsonElement segment) => segment[0].GetString() switch
    {
        "line" => new ProfileLineRecord(ReadPoint(segment[1]), ReadPoint(segment[2])),
        "arc" => new ProfileArcRecord(ReadPoint(segment[1]), segment[2].GetDouble(), segment[3].GetDouble(), segment[4].GetDouble()),
        "cubic" => new ProfileBezierRecord([ReadPoint(segment[1]), ReadPoint(segment[2]), ReadPoint(segment[3]), ReadPoint(segment[4])]),
        _ => throw new InvalidOperationException("Unknown fixture segment."),
    };

    private static Coordinate2 ReadPoint(JsonElement point) => new(point[0].GetDouble(), point[1].GetDouble());

    private static async Task CheckPoint(Coordinate2 actual, JsonElement expected)
    {
        await Assert.That(actual.X).IsEqualTo(expected[0].GetDouble()).Within(1e-9);
        await Assert.That(actual.Y).IsEqualTo(expected[1].GetDouble()).Within(1e-9);
    }
}
