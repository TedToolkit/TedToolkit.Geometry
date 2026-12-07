using System.Text.Json;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class SheetDevelopedBeadTests
{
    [Test]
    [Arguments("base-identity")]
    [Arguments("base-mirrored")]
    [Arguments("rotated-flat")]
    [Arguments("rotated-mirrored-flat")]
    [Arguments("reversed-far-flange")]
    [Arguments("disabled-placement")]
    [Arguments("invalid-bead-before-placement")]
    public async Task Should_match_the_fixed_flat_bead_outline_and_crown_dimensions(string key)
    {
        var input = (await SolidCoreReference.ReadRecord("sheet_developed_beads", "TEDTOOLKIT_SHEET_DEVELOPED_BEADS_REFERENCE", key)).Record;
        var (sheet, flat) = ReadBracket(input);
        var fold = SheetDevelopmentOperations.Fold(sheet, flat, [new(default, new(1, 0, 0), new(0, 1, 0))]);
        var section = input.GetProperty("section");
        var bead = new SheetBeadRecord(input.GetProperty("panel").GetInt32(), Point(input.GetProperty("start")),
            Point(input.GetProperty("end")), input.GetProperty("far").GetBoolean(),
            new(section[0].GetDouble(), section[1].GetDouble(), section[2].GetDouble(), section[3].GetDouble(),
                section[4].GetDouble(), section[5].GetDouble()));
        var expected = input.GetProperty("result");
        var success = SheetDevelopmentOperations.TryDevelopBead(fold, bead, input.GetProperty("thickness").GetDouble(),
            input.GetProperty("mirror").GetBoolean(), out var developed, out var failure);
        await Assert.That(success).IsEqualTo(!expected.TryGetProperty("refusal", out var refusal)).Because(key);
        if (!success)
        {
            await Assert.That(developed).IsNull();
            await Assert.That(failure.Reason.ToString()).IsEqualTo(refusal.GetString());
            return;
        }
        var outline = developed!;
        await CheckPoint(outline.Centerline.Start, expected.GetProperty("start"));
        await CheckPoint(outline.Centerline.End, expected.GetProperty("end"));
        await Assert.That(outline.CrownWidth).IsEqualTo(expected.GetProperty("crownWidth").GetDouble()).Within(2e-10);
        await Assert.That(outline.CrownLength).IsEqualTo(expected.GetProperty("crownLength").GetDouble()).Within(2e-10);
        var corners = expected.GetProperty("footprint");
        await Assert.That(outline.Footprint.Length).IsEqualTo(4);
        var signedDoubleArea = 0d;
        for (var i = 0; i < outline.Footprint.Length; i++)
        {
            var first = outline.Footprint[i];
            var second = outline.Footprint[(i + 1) % outline.Footprint.Length];
            signedDoubleArea += first.X * second.Y - first.Y * second.X;
            await CheckPoint(first, corners[i]);
        }
        await Assert.That(signedDoubleArea > 0).IsTrue();
    }

    private static (SheetDefinitionRecord Sheet, SheetDevelopmentRecord Flat) ReadBracket(JsonElement input)
    {
        var origin = new SheetJointAnchorRecord(0, default, new(1, 0));
        var joint = new SheetConnectionRecord.Bend(Math.PI / 2, 2, true, SheetBendDatumRecord.Sharp,
            new(0, 100), new(0, 100)) { TrimSecondTail = true };
        var sheet = new SheetDefinitionRecord(2, .5,
            [new("base", new SheetPanelSurfaceRecord.Plane(), Rectangle(0, 60)),
             new("flange", new SheetPanelSurfaceRecord.Plane(), Rectangle(-20, 0))],
            [new(origin, origin with { Panel = 1 }, joint)]);
        var at = input.GetProperty("placement");
        var placement = new RigidTransform2dRecord(at[0].GetDouble(), at[1].GetDouble(), new(at[2].GetDouble(), at[3].GetDouble()));
        return (sheet, SheetDevelopmentOperations.Develop(sheet, [new(0, placement)]));
    }

    private static PlanarProfileRegionRecord Rectangle(double low, double high) => new(new([
        new ProfileLineRecord(new(0, low), new(100, low)),
        new ProfileLineRecord(new(100, low), new(100, high)),
        new ProfileLineRecord(new(100, high), new(0, high)),
        new ProfileLineRecord(new(0, high), new(0, low)),
    ]), []);

    private static Coordinate2 Point(JsonElement value) => new(value[0].GetDouble(), value[1].GetDouble());

    private static async Task CheckPoint(Coordinate2 point, JsonElement native)
    {
        await Assert.That(point.X).IsEqualTo(native[0].GetDouble()).Within(2e-10);
        await Assert.That(point.Y).IsEqualTo(native[1].GetDouble()).Within(2e-10);
    }
}
