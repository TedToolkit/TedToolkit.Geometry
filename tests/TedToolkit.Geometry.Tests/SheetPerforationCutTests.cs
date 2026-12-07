using System.Text.Json;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class SheetPerforationCutTests
{
    [Test]
    [Arguments("flat-bend-and-mass-only")]
    [Arguments("hole-empty-panel-region")]
    [Arguments("rolled-panel-excluded")]
    [Arguments("two-flat-panels")]
    [Arguments("invalid-mass-only-hole")]
    [Arguments("same-field-overlap")]
    [Arguments("different-fields-touch")]
    [Arguments("different-fields-clear")]
    [Arguments("grid-cell-contact")]
    [Arguments("grid-size-pair-contact")]
    [Arguments("keep-out-before-field-contact")]
    [Arguments("keep-out-just-clear")]
    [Arguments("circular-keep-out")]
    [Arguments("cubic-keep-out-reached")]
    [Arguments("cubic-keep-out-clear-under-control-hull")]
    [Arguments("bend-tab-excluded")]
    [Arguments("two-bends-excluded")]
    [Arguments("zero-length-zone-ignored")]
    public async Task Should_match_the_pinned_cut_outlines_or_field_refusal(string key)
    {
        var input = (await SolidCoreReference.ReadRecord("sheet_perforation_cuts", "TEDTOOLKIT_SHEET_PERFORATION_CUTS_REFERENCE", key)).Record;
        var panels = input.GetProperty("panels").EnumerateArray().Select(panel => panel.GetBoolean()).ToArray();
        var material = input.GetProperty("material").EnumerateArray().Select(ReadMaterial).ToArray();
        var bends = input.GetProperty("bends").EnumerateArray().Select(ReadBend).ToArray();
        var holes = input.GetProperty("holes").EnumerateArray().Select(hole => new SheetPerforationCutRequestRecord(
            new(Point(hole[0]), hole[1].GetDouble()), hole[2].GetUInt64(), hole[3].GetBoolean())).ToArray();
        var keepOut = input.GetProperty("keepOut").EnumerateArray().Select(ReadRegion).ToArray();
        var expected = input.GetProperty("result");
        var success = SheetDevelopmentOperations.TryPlanPerforationCuts(panels, material, bends, holes, keepOut, out var cuts,
            out var failure);
        await Assert.That(success).IsEqualTo(!expected.TryGetProperty("refusal", out var reason)).Because(key);
        if (!success)
        {
            await Assert.That(cuts.IsEmpty).IsTrue();
            await Assert.That(failure.Reason.ToString()).IsEqualTo(reason.GetString());
            var fields = expected.GetProperty("fields");
            var first = fields.GetArrayLength() >= 1 ? fields[0].GetUInt64() : (ulong?)null;
            var second = fields.GetArrayLength() == 2 ? fields[1].GetUInt64() : (ulong?)null;
            await Assert.That(failure.FirstField).IsEqualTo(first);
            await Assert.That(failure.SecondField).IsEqualTo(second);
            return;
        }
        var native = expected.GetProperty("cuts");
        await Assert.That(cuts.Length).IsEqualTo(native.GetArrayLength());
        for (var i = 0; i < cuts.Length; i++)
        {
            var cut = cuts[i];
            await Assert.That(cut.HasValue).IsEqualTo(native[i].ValueKind != JsonValueKind.Null).Because($"hole {i}");
            if (cut is not { } placed)
                continue;
            await Assert.That(placed.Panel).IsEqualTo(native[i][0].GetInt32());
            var outline = ReadLoop(native[i][1]);
            await Assert.That(placed.Outline.Segments.SequenceEqual(outline.Segments)).IsTrue().Because($"outline of hole {i}");
        }
    }

    private static SheetPerforationBendZoneRecord ReadBend(JsonElement bend)
    {
        var panels = bend.GetProperty("panels");
        var near = bend.GetProperty("near");
        var far = bend.GetProperty("far");
        return new(new(0, panels[0].GetInt32(), panels[1].GetInt32(), ReadRegion(bend.GetProperty("region")),
                new(Point(near[0]), Point(near[1])), new(Point(far[0]), Point(far[1]))),
            bend.GetProperty("angle").GetDouble(), [.. bend.GetProperty("tabs").EnumerateArray().Select(ReadMaterial)]);
    }

    private static SheetPerforationMaterialRecord ReadMaterial(JsonElement material) =>
        new(material[0].GetInt32(), ReadRegion(material[1]));

    private static PlanarProfileRegionRecord ReadRegion(JsonElement region) =>
        new(ReadLoop(region.GetProperty("outer")), [.. region.GetProperty("holes").EnumerateArray().Select(ReadLoop)]);

    private static PlanarProfileLoopRecord ReadLoop(JsonElement loop) => new([.. loop.EnumerateArray().Select(ReadSegment)]);

    private static ProfileSegmentRecord ReadSegment(JsonElement segment) => segment[0].GetString() switch
    {
        "line" => new ProfileLineRecord(Point(segment[1]), Point(segment[2])),
        "arc" => new ProfileArcRecord(Point(segment[1]), segment[2].GetDouble(), segment[3].GetDouble(), segment[4].GetDouble()),
        "cubic" => new ProfileBezierRecord([Point(segment[1]), Point(segment[2]), Point(segment[3]), Point(segment[4])]),
        _ => throw new InvalidOperationException("Unknown perforation fixture segment."),
    };

    private static Coordinate2 Point(JsonElement point) => new(point[0].GetDouble(), point[1].GetDouble());
}
