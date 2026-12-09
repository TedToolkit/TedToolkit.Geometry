using System.Text.Json;
using System.Text.Json.Nodes;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.CadIr;

namespace TedToolkit.Geometry.Tests;

internal sealed class CadIrDocumentCarrierFitTests
{
    private const string Local = "fit:local";
    private const string Sibling = "fit:sibling";
    private const string LocalBody = Local + ":body#0";
    private const string SiblingBody = Sibling + ":body#0";
    private const string LocalRegion = Local + ":region#0";
    private const double Low = 1e-7;
    private const double High = 1e-6;

    /// <summary>Uses the document point extent and linear tolerance for placement while retaining each region's authored geometry and tolerance.</summary>
    [Test]
    [Arguments(0d, 500_000d, High, High, false, 0d, true)]
    [Arguments(0d, 4_000_000d, High, High, false, 0d, false)]
    [Arguments(500_000d, 100_000d, Low, Low, false, 0d, false)]
    [Arguments(500_000d, 100_000d, Low, Low, true, 0d, false)]
    [Arguments(500_000d, 100_000d, High, Low, false, 0d, true)]
    [Arguments(0d, 500_000d, High, High, false, 4_000_000d, false)]
    [Arguments(0d, 100_000d, 1e-10, Low, false, 0d, true)]
    public async Task Should_hold_a_placed_face_to_the_document_extent_and_tolerance(double localX, double siblingX,
        double documentTolerance, double bodyTolerance, bool raiseFaceTolerance, double detachedPointX, bool fits)
    {
        var stock = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(localX, 0, 0)), 10, 10, 10);
        var sibling = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(siblingX, 0, 0)), 10, 10, 10);
        var payload = CadIrGeometryWriter.WriteBodies(
        [
            new(BrepConverter.ToRecordWithRadialUses(stock) with { Tolerance = bodyTolerance }, Local),
            new(BrepConverter.ToRecordWithRadialUses(sibling) with { Tolerance = bodyTolerance }, Sibling),
        ], documentTolerance);
        var document = JsonNode.Parse(payload)!;
        var model = document["model"]!;
        var support = ReadLocalPlane(model);
        var face = model["faces"]!.AsArray().OfType<JsonObject>().Single(row => Text(row, "surface") == Text(support, "id"));
        var faceId = Text(face, "id");
        var localTolerance = raiseFaceTolerance ? High : bodyTolerance;
        if (raiseFaceTolerance)
            face["tolerance"] = localTolerance;
        if (detachedPointX != 0)
            model["points"]!.AsArray().Add(new JsonObject
            {
                ["id"] = "fit:detached:point#0",
                ["position"] = new JsonObject { ["x"] = detachedPointX, ["y"] = 0, ["z"] = 0 },
            });

        var raw = JsonSerializer.SerializeToUtf8Bytes(document);
        await CheckPair(CadIrGeometryReader.ReadBodies(raw), faceId, stock, sibling, localTolerance, bodyTolerance);
        Place(support);

        var placed = JsonSerializer.SerializeToUtf8Bytes(document);
        var strict = CadIrGeometryReader.ReadBodies(placed);
        var recovery = CadIrGeometryReader.ReadBodiesRecoveringFaces(placed);
        if (fits)
        {
            await CheckPair(strict, faceId, stock, sibling, localTolerance, bodyTolerance);
            await CheckPair(recovery, faceId, stock, sibling, localTolerance, bodyTolerance);
            return;
        }

        var failure = strict.Failures.Single();
        await Assert.That((failure.BodyId, failure.RegionId)).IsEqualTo((LocalBody, LocalRegion));
        await Assert.That(failure.Message).Contains("placement roundoff");
        var strictSibling = strict.Regions.Single();
        await Assert.That(strictSibling.BodyId).IsEqualTo(SiblingBody);
        await CheckWhole(strictSibling, sibling, bodyTolerance);

        await Assert.That(recovery.Failures.IsEmpty).IsTrue();
        await Assert.That(recovery.Regions.Length).IsEqualTo(2);
        await CheckWhole(recovery.Regions.Single(region => region.BodyId == SiblingBody), sibling, bodyTolerance);
        var local = recovery.Regions.Single(region => region.BodyId == LocalBody);
        await Assert.That(local.RegionId).IsEqualTo(LocalRegion);
        var omission = local.OmittedFaces.Single();
        await Assert.That(omission.FaceId).IsEqualTo(faceId);
        await Assert.That(omission.Message).Contains("placement roundoff");
        await Assert.That(local.FaceOrigins.Contains(faceId)).IsFalse();
        local.Record.ValidateTopology(requireMatchingTrimParameters: true);
        var open = BrepConverter.ToKernel(local.Record, validateTopology: true);
        await Assert.That((open.Faces.Length, open.Edges.Length, open.Vertices.Length)).IsEqualTo((5, 12, 8));
        await Assert.That(open.IsManifoldSolid).IsFalse();
        await Assert.That(open.GetSurfaceArea(1e-8)).IsEqualTo(500d).Within(High);
        await Assert.That(HeldUnchanged(stock, open)).IsTrue();
    }

    /// <summary>Leaves an unreferenced malformed point to the extent-dependent placement that needs it.</summary>
    [Test]
    public async Task Should_recover_an_extent_dependent_face_when_an_unreferenced_point_cannot_supply_reach()
    {
        var stock = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 10);
        var payload = CadIrGeometryWriter.WriteBody(BrepConverter.ToRecordWithRadialUses(stock) with { Tolerance = High }, Local);
        var document = JsonNode.Parse(payload)!;
        var model = document["model"]!;
        var plane = ReadLocalPlane(model);
        var ball = AuthorWholeSphere(model);
        var faceId = Text(model["faces"]!.AsArray().OfType<JsonObject>().Single(row => Text(row, "surface") == Text(plane, "id")), "id");
        model["points"]!.AsArray().Add(new JsonObject { ["id"] = "fit:unused:point#0" });

        var unplaced = CadIrGeometryReader.ReadBodies(JsonSerializer.SerializeToUtf8Bytes(document));
        await Assert.That(unplaced.Failures.IsEmpty).IsTrue();
        await CheckWhole(unplaced.Regions.Single(region => region.BodyId == LocalBody), stock, High, faceId);
        await CheckSphere(unplaced.Regions.Single(region => region.BodyId == SiblingBody));

        Place(plane);
        Place(ball);
        var placed = JsonSerializer.SerializeToUtf8Bytes(document);
        var strict = CadIrGeometryReader.ReadBodies(placed);
        var failure = strict.Failures.Single();
        await Assert.That((failure.BodyId, failure.RegionId)).IsEqualTo((LocalBody, LocalRegion));
        await Assert.That(failure.Message).Contains("placement roundoff");
        await CheckSphere(strict.Regions.Single());

        var recovery = CadIrGeometryReader.ReadBodiesRecoveringFaces(placed);
        await Assert.That(recovery.Failures.IsEmpty).IsTrue();
        await CheckSphere(recovery.Regions.Single(region => region.BodyId == SiblingBody));
        var local = recovery.Regions.Single(region => region.BodyId == LocalBody);
        await Assert.That(local.OmittedFaces.Single().FaceId).IsEqualTo(faceId);
        await Assert.That(local.OmittedFaces.Single().Message).Contains("placement roundoff");
        local.Record.ValidateTopology(requireMatchingTrimParameters: true);
        var open = BrepConverter.ToKernel(local.Record, validateTopology: true);
        await Assert.That((open.Faces.Length, open.Edges.Length, open.Vertices.Length)).IsEqualTo((5, 12, 8));
        await Assert.That(HeldUnchanged(stock, open)).IsTrue();
    }

    private static async Task CheckSphere(CadIrImportedRegion region)
    {
        await Assert.That(region.BodyId).IsEqualTo(SiblingBody);
        await Assert.That(region.OmittedFaces.IsEmpty).IsTrue();
        region.Record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(region.Record, validateTopology: true);
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((1, 1, 2));
        await Assert.That(body.GetFace(new(0)).SurfaceLabel is SphereFaceLabel { Radius: 5d }).IsTrue();
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        var poles = body.Vertices.ToArray().Select(vertex => vertex.Point).ToHashSet();
        await Assert.That(poles.SetEquals([new Point3d(100, 0, -5), new Point3d(100, 0, 5)])).IsTrue();
    }

    private static async Task CheckPair(CadIrGeometryImport result, string faceId, Brep stock, Brep sibling,
        double localTolerance, double siblingTolerance)
    {
        await Assert.That(result.Failures.IsEmpty).IsTrue();
        await Assert.That(result.Regions.Length).IsEqualTo(2);
        var local = result.Regions.Single(region => region.BodyId == LocalBody);
        await CheckWhole(local, stock, localTolerance, faceId);
        await CheckWhole(result.Regions.Single(region => region.BodyId == SiblingBody), sibling, siblingTolerance);
    }

    private static async Task CheckWhole(CadIrImportedRegion region, Brep stock, double expectedTolerance, string? faceId = null)
    {
        await Assert.That(region.OmittedFaces.IsEmpty).IsTrue();
        region.Record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(region.Record, validateTopology: true);
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((6, 12, 8));
        await Assert.That(body.IsManifoldSolid).IsTrue();
        var full = body.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(full.IsValid).IsTrue().Because(string.Join(" | ", full.Findings));
        await Assert.That(body.Tolerance).IsEqualTo(expectedTolerance);
        await Assert.That(HeldUnchanged(stock, body)).IsTrue();
        await Assert.That(body.GetSurfaceArea(1e-8)).IsEqualTo(600d).Within(High);
        await Assert.That(body.GetVolume(1e-8)).IsEqualTo(1000d).Within(High);
        if (faceId is null)
            return;
        var face = region.FaceOrigins.IndexOf(faceId);
        await Assert.That(face).IsGreaterThanOrEqualTo(0);
        await Assert.That(body.GetFace(new(face)).Plane is { Origin.Z: 0, AxisU.Z: 0, AxisV.Z: 0 }).IsTrue();
    }

    private static JsonObject AuthorWholeSphere(JsonNode model)
    {
        const string region = Sibling + ":region#0", shell = Sibling + ":shell#0";
        const string face = Sibling + ":face#0", surface = Sibling + ":surface#0";
        model["bodies"]!.AsArray().Add(new JsonObject { ["id"] = SiblingBody, ["kind"] = "solid", ["regions"] = new JsonArray(region) });
        model["regions"]!.AsArray().Add(new JsonObject { ["id"] = region, ["body"] = SiblingBody, ["shells"] = new JsonArray(shell) });
        model["shells"]!.AsArray().Add(new JsonObject
        {
            ["id"] = shell, ["region"] = region, ["members"] = new JsonArray(new JsonObject { ["kind"] = "face", ["id"] = face }),
        });
        // Whole analytic sphere with no ring, as in the ordinary CADIR whole-sphere import fixture.
        model["faces"]!.AsArray().Add(new JsonObject
        {
            ["id"] = face, ["surface"] = surface, ["shell"] = shell, ["sense"] = "forward",
            ["loops"] = new JsonObject { ["classification"] = "unspecified", ["loops"] = new JsonArray() },
        });
        var support = new JsonObject
        {
            ["id"] = surface,
            ["geometry"] = new JsonObject
            {
                ["kind"] = "sphere", ["center"] = Point(100, 0, 0), ["axis"] = Point(0, 0, 1),
                ["ref_direction"] = Point(1, 0, 0), ["radius"] = 5d,
            },
        };
        model["surfaces"]!.AsArray().Add(support);
        return support;
    }

    private static JsonObject Point(double x, double y, double z) => new() { ["x"] = x, ["y"] = y, ["z"] = z };

    private static JsonObject ReadLocalPlane(JsonNode model) => model["surfaces"]!.AsArray().OfType<JsonObject>().Single(row =>
        Text(row, "id").StartsWith(Local + ":", StringComparison.Ordinal) && IsFixedPlane(row["geometry"]!));

    private static void Place(JsonObject support) => support["geometry"] = new JsonObject
    {
        ["kind"] = "transformed",
        ["basis"] = support["geometry"]!.DeepClone(),
        // The pinned near similarity fixes the z=0 plane pointwise.
        ["transform"] = new JsonArray(new JsonArray(1, 0, 0, 0), new JsonArray(0, 1, 0, 0), new JsonArray(0, 0, 1 + 1e-14, 0)),
    };

    private static bool IsFixedPlane(JsonNode geometry) =>
        Text(geometry, "kind") == "plane" && Number(geometry["origin"]!, "z") == 0 &&
        Number(geometry["normal"]!, "x") == 0 && Number(geometry["normal"]!, "y") == 0 &&
        Math.Abs(Number(geometry["normal"]!, "z")) == 1 && Number(geometry["u_axis"]!, "z") == 0;
    private static bool HeldUnchanged(Brep original, Brep read) => original.Vertices.ToArray().Select(vertex => vertex.Point).ToHashSet()
        .SetEquals(read.Vertices.ToArray().Select(vertex => vertex.Point));
    private static string Text(JsonNode row, string key) => row[key]!.GetValue<string>();
    private static double Number(JsonNode node, string key) => node[key]!.GetValue<double>();
}
