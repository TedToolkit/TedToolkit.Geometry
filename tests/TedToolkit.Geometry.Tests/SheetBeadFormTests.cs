using System.Text.Json;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class SheetBeadFormTests
{
    [Test]
    [Arguments("near-base")]
    [Arguments("far-flange")]
    [Arguments("equal-flank-and-ramp-angle")]
    [Arguments("asymmetric-radii-on-turned-base")]
    [Arguments("unplaced-form")]
    [Arguments("invalid-form-before-placement")]
    public async Task Should_match_the_pinned_formed_skins_and_closed_face_boundaries(string key)
    {
        var input = (await SolidCoreReference.ReadRecord("sheet_bead_forms", "TEDTOOLKIT_SHEET_BEAD_FORMS_REFERENCE", key)).Record;
        var root = input.GetProperty("root");
        var fold = FoldBracket(new(Point3(root[0]), Point3(root[1]), Point3(root[2])));
        var section = input.GetProperty("section");
        var bead = new SheetBeadRecord(input.GetProperty("panel").GetInt32(), Point(input.GetProperty("start")),
            Point(input.GetProperty("end")), input.GetProperty("far").GetBoolean(),
            new(section[0].GetDouble(), section[1].GetDouble(), section[2].GetDouble(), section[3].GetDouble(),
                section[4].GetDouble(), section[5].GetDouble()));
        var expected = input.GetProperty("result");
        var success = SheetDevelopmentOperations.TryBuildBeadForm(fold, bead, input.GetProperty("thickness").GetDouble(), out var form,
            out var failure);
        await Assert.That(success).IsEqualTo(!expected.TryGetProperty("refusal", out var refusal)).Because(key);
        if (!success)
        {
            await Assert.That(form).IsNull();
            await Assert.That(failure.Reason.ToString()).IsEqualTo(refusal.GetString());
            return;
        }

        var roundTripped = JsonSerializer.Deserialize<SheetBeadFormRecord>(JsonSerializer.Serialize(form))!;
        var nativeFaces = expected.GetProperty("faces");
        await Assert.That(roundTripped.Faces.Length).IsEqualTo(26);
        await Assert.That(roundTripped.Faces.Length).IsEqualTo(nativeFaces.GetArrayLength());
        await Assert.That(roundTripped.Faces.Select(face => face.Id).Distinct().Count()).IsEqualTo(roundTripped.Faces.Length);
        var expectedOpening = expected.GetProperty("opening");
        await Assert.That(roundTripped.Opening.Length).IsEqualTo(4);
        for (var i = 0; i < roundTripped.Opening.Length; i++)
            await Check(roundTripped.Opening[i], expectedOpening[i]);
        await Check(roundTripped.Center, expected.GetProperty("center"));
        for (var i = 0; i < roundTripped.Faces.Length; i++)
            await CheckFace(roundTripped.Faces[i], nativeFaces[i]);
    }

    private static async Task CheckFace(SheetBeadFormFaceRecord face, JsonElement expected)
    {
        var part = expected.GetProperty("part");
        await Assert.That(face.Id.Part.ToString()).IsEqualTo(part[0].GetString());
        await Assert.That(face.Id.Section is { } section ? (int?)section : null)
            .IsEqualTo(part[1].ValueKind == JsonValueKind.Null ? default(int?) : part[1].GetInt32());
        await Assert.That(face.Id.IsTop).IsEqualTo(expected.GetProperty("top").GetBoolean());
        await Check(face.Probe, expected.GetProperty("probe"));
        await Check(face.Outward, expected.GetProperty("outward"));
        var nativeSurface = expected.GetProperty("surface");
        await Assert.That(face.Extrusion.HasValue).IsEqualTo(nativeSurface.ValueKind != JsonValueKind.Null);
        if (face.Extrusion is { } extrusion)
        {
            await Check(extrusion.Start, nativeSurface[0]);
            await Check(extrusion.Midpoint, nativeSurface[1]);
            await Check(extrusion.End, nativeSurface[2]);
            await Check(extrusion.Sweep, nativeSurface[3]);
        }
        var edges = expected.GetProperty("edges");
        await Assert.That(face.Boundary.Length).IsEqualTo(edges.GetArrayLength()).Because(face.Id.ToString());
        for (var i = 0; i < face.Boundary.Length; i++)
        {
            var edge = face.Boundary[i];
            var next = face.Boundary[(i + 1) % face.Boundary.Length];
            var end = edge is SheetBeadEdgeRecord.Line lineEnd ? lineEnd.End : ((SheetBeadEdgeRecord.CubicChain)edge).Controls[^1];
            var nextStart = next is SheetBeadEdgeRecord.Line lineStart ? lineStart.Start : ((SheetBeadEdgeRecord.CubicChain)next).Controls[0];
            await Assert.That(Distance(end, nextStart)).IsEqualTo(0).Within(1e-10).Because(face.Id.ToString());
            if (edge is SheetBeadEdgeRecord.Line line)
            {
                await Assert.That(edges[i][0].GetString()).IsEqualTo("line");
                await Check(line.Start, edges[i][1]);
                await Check(line.End, edges[i][2]);
            }
            else if (edge is SheetBeadEdgeRecord.CubicChain chain)
            {
                await Assert.That(edges[i][0].GetString()).IsEqualTo("chain");
                var controls = edges[i][1];
                await Assert.That(chain.Controls.Length).IsEqualTo(controls.GetArrayLength()).Because(face.Id.ToString());
                var maximum = 0d;
                for (var j = 0; j < chain.Controls.Length; j++)
                    maximum = Math.Max(maximum, Distance(chain.Controls[j], Point3(controls[j])));
                await Assert.That(maximum).IsEqualTo(0).Within(2e-9).Because(face.Id.ToString());
            }
        }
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

    private static Coordinate2 Point(JsonElement value) => new(value[0].GetDouble(), value[1].GetDouble());
    private static Coordinate3 Point3(JsonElement value) => new(value[0].GetDouble(), value[1].GetDouble(), value[2].GetDouble());

    private static async Task Check(Coordinate2 actual, JsonElement reference)
    {
        var expected = Point(reference);
        await Assert.That(double.Hypot(actual.X - expected.X, actual.Y - expected.Y)).IsEqualTo(0).Within(2e-10);
    }

    private static async Task Check(Coordinate3 actual, JsonElement reference) =>
        await Assert.That(Distance(actual, Point3(reference))).IsEqualTo(0).Within(2e-9);

    private static double Distance(Coordinate3 a, Coordinate3 b) =>
        double.Hypot(double.Hypot(a.X - b.X, a.Y - b.Y), a.Z - b.Z);
}
