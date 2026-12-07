using System.Text.Json;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class SheetPanelGeometryTests
{
    [Test]
    [Arguments("same-perforation")]
    [Arguments("near-center-and-radius")]
    [Arguments("center-at-limit")]
    [Arguments("radius-at-limit")]
    [Arguments("zero-tolerance")]
    [Arguments("nonfinite-center")]
    [Arguments("nonfinite-tolerance")]
    public async Task Should_match_pinned_strict_perforation_identity(string key)
    {
        var input = await ReadCase(key);
        var first = input.GetProperty("a");
        var second = input.GetProperty("b");
        var actual = SheetDevelopmentOperations.AreSamePerforation(new(Point(first[0]), Number(first[1])),
            new(Point(second[0]), Number(second[1])), Number(input.GetProperty("tolerance")));
        await Assert.That(actual).IsEqualTo(input.GetProperty("result").GetBoolean()).Because(key);
    }

    [Test]
    [Arguments("near-panel-line")]
    [Arguments("opposed-normal-far-line")]
    [Arguments("tilted-root-flange-line")]
    [Arguments("too-far-from-sheet-face")]
    [Arguments("within-sheet-face-tolerance")]
    [Arguments("oblique-drawing-plane")]
    [Arguments("missing-sheet-panel")]
    public async Task Should_match_the_fixed_panel_chart_or_plane_refusal(string key)
    {
        var input = await ReadCase(key);
        var root = input.GetProperty("root");
        var fold = FoldBracket(new(Point3(root[0]), Point3(root[1]), Point3(root[2])));
        var success = SheetDevelopmentOperations.TryGetLineInPanelChart(fold, input.GetProperty("panel").GetInt32(), 2,
            Point3(input.GetProperty("origin")), Point3(input.GetProperty("normal")), Point3(input.GetProperty("start")),
            Point3(input.GetProperty("end")), out var projected, out var far);
        var expected = input.GetProperty("result");
        await Assert.That(success).IsEqualTo(expected.ValueKind != JsonValueKind.Null).Because(key);
        if (success)
        {
            var line = projected!;
            await Check(line.Start, expected[0]);
            await Check(line.End, expected[1]);
            await Assert.That(far).IsEqualTo(expected[2].GetBoolean());
        }
        else
            await Assert.That(projected).IsNull();
    }

    [Test]
    [Arguments("direction-below-length-floor")]
    [Arguments("direction-at-length-floor")]
    [Arguments("direction-above-length-floor")]
    [Arguments("nearly-parallel-directions")]
    [Arguments("crossing-near-parallel-directions")]
    public async Task Should_match_the_native_planar_direction_floor_and_cross_threshold(string key)
    {
        var input = await ReadCase(key);
        var first = ReadZone(input.GetProperty("first"));
        var second = ReadZone(input.GetProperty("second"));
        await Assert.That(SheetDevelopmentOperations.FlatBendDirectionsCross(first, second))
            .IsEqualTo(input.GetProperty("result").GetBoolean()).Because(key);
    }

    private static DevelopedSheetBendRecord ReadZone(JsonElement ends)
    {
        var boundary = Rectangle(0, 1);
        var line = new ProfileLineRecord(Point(ends[0]), Point(ends[1]));
        return new(0, 0, 1, boundary, line, line);
    }

    private static SheetFold FoldBracket(FrameRecord root)
    {
        var anchor = new SheetJointAnchorRecord(0, default, new(1, 0));
        var joint = new SheetConnectionRecord.Bend(Math.PI / 2, 2, true, SheetBendDatumRecord.Sharp,
            new(0, 100), new(0, 100)) { TrimSecondTail = true };
        var sheet = new SheetDefinitionRecord(2, .5,
            [new("base", new SheetPanelSurfaceRecord.Plane(), Rectangle(0, 60)),
             new("flange", new SheetPanelSurfaceRecord.Plane(), Rectangle(-20, 0))],
            [new(anchor, anchor with { Panel = 1 }, joint)]);
        var flat = SheetDevelopmentOperations.Develop(sheet, [new(0, RigidTransform2dRecord.Identity)]);
        return SheetDevelopmentOperations.Fold(sheet, flat, [root]);
    }

    private static PlanarProfileRegionRecord Rectangle(double low, double high) => new(new([
        new ProfileLineRecord(new(0, low), new(100, low)),
        new ProfileLineRecord(new(100, low), new(100, high)),
        new ProfileLineRecord(new(100, high), new(0, high)),
        new ProfileLineRecord(new(0, high), new(0, low)),
    ]), []);

    private static async Task<JsonElement> ReadCase(string key) =>
        (await SolidCoreReference.ReadRecord("sheet_panel_geometry", "TEDTOOLKIT_SHEET_PANEL_GEOMETRY_REFERENCE", key)).Record;

    private static double Number(JsonElement value) => value.ValueKind == JsonValueKind.Null ? double.NaN : value.GetDouble();
    private static Coordinate2 Point(JsonElement point) => new(Number(point[0]), Number(point[1]));
    private static Coordinate3 Point3(JsonElement point) => new(point[0].GetDouble(), point[1].GetDouble(), point[2].GetDouble());

    private static async Task Check(Coordinate2 actual, JsonElement expected)
    {
        await Assert.That(actual.X).IsEqualTo(expected[0].GetDouble()).Within(1e-10);
        await Assert.That(actual.Y).IsEqualTo(expected[1].GetDouble()).Within(1e-10);
    }
}
