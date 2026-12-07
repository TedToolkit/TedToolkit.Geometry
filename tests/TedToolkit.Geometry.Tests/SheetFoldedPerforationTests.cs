using System.Text.Json;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class SheetFoldedPerforationTests
{
    [Test]
    [Arguments("toward-three-parts")]
    [Arguments("away-three-parts")]
    [Arguments("off-center-neutral-and-oblique")]
    [Arguments("hole-center-on-panel")]
    [Arguments("across-bend-end")]
    [Arguments("outside-material")]
    [Arguments("missing-panel-index")]
    [Arguments("tab-rides-with-panel")]
    [Arguments("two-bend-refusal")]
    [Arguments("invalid-thickness-folded")]
    [Arguments("invalid-hole-folded")]
    public async Task Should_match_pinned_folded_hole_mass_and_refusal(string key)
    {
        var input = (await SolidCoreReference.ReadRecord("sheet_folded_perforation", "TEDTOOLKIT_SHEET_FOLDED_PERFORATION_REFERENCE", key)).Record;
        var (development, fold) = FoldBracket(input);
        var material = development.Panels.Select((panel, i) => new SheetPerforationMaterialRecord(i, panel!.Region)).ToArray();
        var zone = development.Bends[0];
        var bends = new List<SheetPerforationBendZoneRecord> { new(zone, Math.PI / 2) };
        switch (input.GetProperty("mode").GetString())
        {
            case "missing-panel":
                material[0] = material[0] with { Panel = material.Length };
                break;
            case "tab":
                var tabOutline = new PlanarProfileLoopRecord([new ProfileArcRecord(Point(input.GetProperty("center")), .75, 0, Math.Tau)]);
                bends[0] = bends[0] with { Tabs = [new(1, new(tabOutline, []))] };
                break;
            case "two-bends":
                bends.Add(bends[0]);
                break;
        }
        var circles = input.GetProperty("holes").EnumerateArray().Select(hole => new SheetHoleRecord(Point(hole[0]), hole[1].GetDouble())).ToArray();
        var expected = input.GetProperty("result");
        var success = SheetDevelopmentOperations.TryMeasureFoldedHoles(fold, material, bends.ToArray(), circles,
            input.GetProperty("thickness").GetDouble(), out var masses, out var refusal);
        await Assert.That(success).IsEqualTo(!expected.TryGetProperty("refusal", out var reason)).Because(key);
        if (!success)
        {
            await Assert.That(masses.IsEmpty).IsTrue();
            await Assert.That(refusal.ToString()).IsEqualTo(reason.GetString());
            return;
        }
        var native = expected.GetProperty("masses");
        await Assert.That(masses.Length).IsEqualTo(native.GetArrayLength());
        for (var i = 0; i < masses.Length; i++)
        {
            var measure = masses[i];
            var reference = native[i];
            await Check(measure.RemovedVolume, reference.GetProperty("volume"));
            await Check(measure.SurfaceAreaChange, reference.GetProperty("area"));
            var center = reference.GetProperty("centroid");
            await Check(measure.Centroid.X, center[0]);
            await Check(measure.Centroid.Y, center[1]);
            await Check(measure.Centroid.Z, center[2]);
            var inertia = reference.GetProperty("inertia");
            await Check(measure.InertiaDiagonal.X, inertia[0][0]);
            await Check(measure.InertiaDiagonal.Y, inertia[1][1]);
            await Check(measure.InertiaDiagonal.Z, inertia[2][2]);
            await Check(measure.InertiaOffDiagonal.X, inertia[1][2]);
            await Check(measure.InertiaOffDiagonal.Y, inertia[2][0]);
            await Check(measure.InertiaOffDiagonal.Z, inertia[0][1]);
        }
    }

    private static (SheetDevelopmentRecord Development, SheetFold Fold) FoldBracket(JsonElement input)
    {
        var anchor = new SheetJointAnchorRecord(0, default, new(1, 0));
        var bend = new SheetConnectionRecord.Bend(Math.PI / 2, 2, input.GetProperty("toward").GetBoolean(),
            SheetBendDatumRecord.Sharp, new(0, 100), new(0, 100)) { TrimSecondTail = true };
        var sheet = new SheetDefinitionRecord(2, input.GetProperty("k").GetDouble(),
            [new("base", new SheetPanelSurfaceRecord.Plane(), Rectangle(0, 60)),
             new("flange", new SheetPanelSurfaceRecord.Plane(), Rectangle(-20, 0))],
            [new(anchor, anchor with { Panel = 1 }, bend)]);
        var development = SheetDevelopmentOperations.Develop(sheet, [new(0, RigidTransform2dRecord.Identity)]);
        var root = new FrameRecord(Point3(input.GetProperty("origin")), Point3(input.GetProperty("x")), Point3(input.GetProperty("y")));
        return (development, SheetDevelopmentOperations.Fold(sheet, development, [root]));
    }

    private static PlanarProfileRegionRecord Rectangle(double low, double high) => new(new([
        new ProfileLineRecord(new(0, low), new(100, low)),
        new ProfileLineRecord(new(100, low), new(100, high)),
        new ProfileLineRecord(new(100, high), new(0, high)),
        new ProfileLineRecord(new(0, high), new(0, low)),
    ]), []);

    private static Coordinate2 Point(JsonElement value) => new(value[0].GetDouble(), value[1].GetDouble());
    private static Coordinate3 Point3(JsonElement value) => new(value[0].GetDouble(), value[1].GetDouble(), value[2].GetDouble());

    private static async Task Check(double actual, JsonElement value)
    {
        var expected = value.GetDouble();
        await Assert.That(actual).IsEqualTo(expected).Within(1e-9 * Math.Max(1, Math.Abs(expected)));
    }
}
