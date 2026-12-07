using System.Text.Json;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class SheetBeadRelationTests
{
    [Test]
    [Arguments("outside-with-gap")]
    [Arguments("clearance-meets-edge")]
    [Arguments("negative-clearance")]
    [Arguments("threshold-circle")]
    [Arguments("inside-rectangle")]
    [Arguments("around-circle")]
    [Arguments("crosses-rectangle")]
    [Arguments("cubic-crosses-grown")]
    [Arguments("cubic-clear-with-gap")]
    [Arguments("around-cubic")]
    [Arguments("empty-outline")]
    [Arguments("nonfinite-clearance")]
    public async Task Should_match_the_pinned_bead_footprint_relation(string key)
    {
        var input = await ReadCase(key);
        var bead = new SheetBeadRecord(0, default, new(0, 20), false, new(3, 18, .7, 1.2, 1.3, 5));
        var outline = ReadLoop(input.GetProperty("outline"));
        var near = input.GetProperty("clearance");
        var clearance = near.ValueKind == JsonValueKind.Null ? double.NaN : near.GetDouble();
        var expected = input.GetProperty("result");
        var success = SheetDevelopmentOperations.TryClassifyBeadFootprint(bead, 1, outline, clearance, out var relation, out var failure);
        await Assert.That(success).IsEqualTo(!expected.TryGetProperty("refusal", out var refusal)).Because(key);
        if (success)
            await Assert.That(relation.ToString()).IsEqualTo(expected.GetProperty("relation").GetString());
        else
            await Assert.That(failure.Reason.ToString()).IsEqualTo(refusal.GetString());
    }

    [Test]
    [Arguments("segment-in-material")]
    [Arguments("segment-through-circle")]
    [Arguments("segment-touches-circle")]
    [Arguments("segment-ends-in-circle")]
    [Arguments("segment-start-on-outer")]
    [Arguments("segment-crosses-notch")]
    [Arguments("segment-through-cubic")]
    [Arguments("segment-above-cubic")]
    public async Task Should_match_pinned_boundary_and_hole_containment(string key)
    {
        var input = await ReadCase(key);
        var region = new PlanarProfileRegionRecord(ReadLoop(input.GetProperty("outer")),
            [.. input.GetProperty("holes").EnumerateArray().Select(ReadLoop)]);
        var line = input.GetProperty("line");
        var actual = SheetDevelopmentOperations.IsSegmentInSheetRegion(region, new(Point(line[0]), Point(line[1])));
        var expected = input.GetProperty("result");
        await Assert.That(actual).IsEqualTo(expected.ValueKind == JsonValueKind.Null ? default(bool?) : expected.GetBoolean()).Because(key);
    }

    private static async Task<JsonElement> ReadCase(string key) =>
        (await SolidCoreReference.ReadRecord("sheet_bead_relations", "TEDTOOLKIT_SHEET_BEAD_RELATIONS_REFERENCE", key)).Record;

    private static PlanarProfileLoopRecord ReadLoop(JsonElement loop) => new([.. loop.EnumerateArray().Select(ReadSegment)]);

    private static ProfileSegmentRecord ReadSegment(JsonElement segment) => segment[0].GetString() switch
    {
        "line" => new ProfileLineRecord(Point(segment[1]), Point(segment[2])),
        "arc" => new ProfileArcRecord(Point(segment[1]), segment[2].GetDouble(), segment[3].GetDouble(), segment[4].GetDouble()),
        "cubic" => new ProfileBezierRecord([Point(segment[1]), Point(segment[2]), Point(segment[3]), Point(segment[4])]),
        _ => throw new InvalidOperationException("Unknown bead relation fixture segment."),
    };

    private static Coordinate2 Point(JsonElement point) => new(point[0].GetDouble(), point[1].GetDouble());
}
