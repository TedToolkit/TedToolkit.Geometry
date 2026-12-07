using System.Text.Json;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class SheetCornerTailTests
{
    [Test]
    [Arguments("setback-reverse-side-with-hole")]
    [Arguments("setback-forward-side-with-hole")]
    [Arguments("setback-consumes-carrier")]
    [Arguments("setback-three-points-forward")]
    [Arguments("setback-three-points-reverse")]
    public async Task Should_match_the_pinned_setback_and_its_source_segments(string key)
    {
        var input = await ReadCase(key);
        var region = ReadRegion(input.GetProperty("input"));
        var expected = input.GetProperty("result");
        var success = SheetDevelopmentOperations.TrySetBackCornerTail(region, Point(input.GetProperty("origin")),
            Point(input.GetProperty("direction")), input.GetProperty("rise").GetDouble(), input.GetProperty("start").GetDouble(),
            Point(input.GetProperty("inward")), input.GetProperty("distance").GetDouble(), out var result);
        await Assert.That(success).IsEqualTo(expected.ValueKind != JsonValueKind.Null).Because(key);
        if (success)
            await CheckEdit(result!, expected);
        else
            await Assert.That(result).IsNull();
    }

    [Test]
    [Arguments("restore-reverse-side")]
    [Arguments("restore-forward-side")]
    [Arguments("restore-and-retarget")]
    [Arguments("restore-and-retarget-forward")]
    [Arguments("restore-and-consume-carrier")]
    [Arguments("repeated-edge-endpoint")]
    [Arguments("side-parallel-to-bend")]
    [Arguments("retarget-other-bend-end")]
    [Arguments("unrelated-high-material")]
    [Arguments("modified-continuation-forward")]
    [Arguments("modified-continuation-reverse")]
    [Arguments("curved-carrier-after-trim")]
    public async Task Should_match_the_pinned_retargeted_region_and_original_extents(string key)
    {
        var input = await ReadCase(key);
        var region = ReadRegion(input.GetProperty("input"));
        var edge = input.GetProperty("edge");
        var anchor = input.GetProperty("anchor");
        var expected = input.GetProperty("result");
        var success = SheetDevelopmentOperations.TryRetargetCornerTail(region, new(Point(edge[0]), Point(edge[1])),
            new(0, Point(anchor[0]), Point(anchor[1])), input.GetProperty("length").GetDouble(), input.GetProperty("old").GetDouble(),
            input.GetProperty("new").GetDouble(), out var result, out var refusal);
        await Assert.That(success).IsEqualTo(!expected.TryGetProperty("refusal", out var reason)).Because(key);
        if (success)
        {
            await Assert.That(refusal).IsEqualTo(SheetCornerTailRefusal.None);
            await CheckEdit(result!, expected);
        }
        else
        {
            await Assert.That(result).IsNull();
            await Assert.That(refusal.ToString()).IsEqualTo(reason.GetString());
        }
    }

    private static async Task CheckEdit(SheetCornerTailEditRecord result, JsonElement expected)
    {
        var actual = JsonSerializer.Deserialize<SheetCornerTailEditRecord>(JsonSerializer.Serialize(result))!;
        var native = ReadRegion(expected.GetProperty("region"));
        await CheckLoop(actual.Region.Outer, native.Outer);
        await Assert.That(actual.Region.Holes.Length).IsEqualTo(native.Holes.Length);
        for (var i = 0; i < native.Holes.Length; i++)
            await CheckLoop(actual.Region.Holes[i], native.Holes[i]);
        var parents = expected.GetProperty("parents");
        await Assert.That(actual.OuterParents.Length).IsEqualTo(native.Outer.Segments.Length);
        for (var i = 0; i < actual.OuterParents.Length; i++)
        {
            var stored = actual.OuterParents[i];
            await Assert.That(stored.HasValue).IsEqualTo(parents[i].ValueKind != JsonValueKind.Null).Because($"segment {i}");
            if (stored is { } set)
            {
                var expectedSet = parents[i].EnumerateArray().Select(parent => new SheetCornerTailParentRecord(parent[0].GetInt32(), parent[1].GetBoolean()));
                await Assert.That(set.SequenceEqual(expectedSet)).IsTrue().Because($"parent set of segment {i}");
            }
        }
    }

    private static async Task CheckLoop(PlanarProfileLoopRecord actual, PlanarProfileLoopRecord expected)
    {
        await Assert.That(actual.Segments.Length).IsEqualTo(expected.Segments.Length);
        for (var i = 0; i < expected.Segments.Length; i++)
        {
            await Assert.That(actual.Segments[i].GetType()).IsEqualTo(expected.Segments[i].GetType());
            if (actual.Segments[i] is ProfileLineRecord line && expected.Segments[i] is ProfileLineRecord expectedLine)
            {
                await CheckPoint(line.Start, expectedLine.Start);
                await CheckPoint(line.End, expectedLine.End);
            }
            else if (actual.Segments[i] is ProfileArcRecord arc && expected.Segments[i] is ProfileArcRecord expectedArc)
            {
                await CheckPoint(arc.Center, expectedArc.Center);
                await Assert.That(arc.Radius).IsEqualTo(expectedArc.Radius).Within(1e-10);
                await Assert.That(arc.StartAngleRadians).IsEqualTo(expectedArc.StartAngleRadians).Within(1e-10);
                await Assert.That(arc.SweepRadians).IsEqualTo(expectedArc.SweepRadians).Within(1e-10);
            }
        }
    }

    private static async Task CheckPoint(Coordinate2 actual, Coordinate2 expected)
    {
        await Assert.That(actual.X).IsEqualTo(expected.X).Within(1e-10);
        await Assert.That(actual.Y).IsEqualTo(expected.Y).Within(1e-10);
    }

    private static async Task<JsonElement> ReadCase(string key) =>
        (await SolidCoreReference.ReadRecord("sheet_corner_tail", "TEDTOOLKIT_SHEET_CORNER_TAIL_REFERENCE", key)).Record;

    private static PlanarProfileRegionRecord ReadRegion(JsonElement region) =>
        new(ReadLoop(region.GetProperty("outer")), [.. region.GetProperty("holes").EnumerateArray().Select(ReadLoop)]);

    private static PlanarProfileLoopRecord ReadLoop(JsonElement loop) => new([.. loop.EnumerateArray().Select(ReadSegment)]);

    private static ProfileSegmentRecord ReadSegment(JsonElement segment) => segment[0].GetString() switch
    {
        "line" => new ProfileLineRecord(Point(segment[1]), Point(segment[2])),
        "arc" => new ProfileArcRecord(Point(segment[1]), segment[2].GetDouble(), segment[3].GetDouble(), segment[4].GetDouble()),
        _ => throw new InvalidOperationException("Unknown corner-tail fixture segment."),
    };

    private static Coordinate2 Point(JsonElement point) => new(point[0].GetDouble(), point[1].GetDouble());
}
