using System.Text.Json;
using System.Text.Json.Nodes;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.CadIr;

namespace TedToolkit.Geometry.Tests;

internal sealed class CadIrPlacedPlaneReachTests
{
    private const double Tolerance = 1e-6;

    /// <summary>Checks the placed plane's reach and keeps the authored face when the composed bound fits.</summary>
    [Test]
    [Arguments(500_000d, 1, false, true)]
    [Arguments(1_200_000d, 1, false, true)]
    [Arguments(2_000_000d, 1, false, false)]
    [Arguments(500_000d, 2, false, true)]
    [Arguments(800_000d, 2, false, false)]
    [Arguments(500_000d, 1, true, false)]
    public async Task Should_hold_a_solved_plane_placement_to_its_carrier_reach(double x, int depth, bool mirror, bool fits)
    {
        var stock = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(x, 0, 0)), 10, 10, 10);
        var record = BrepConverter.ToRecordWithRadialUses(stock) with { Tolerance = Tolerance };
        var unmoved = CadIrGeometryWriter.WriteBody(record, "reach:box");
        var json = JsonNode.Parse(unmoved)!;
        var model = json["model"]!;
        var surface = model["surfaces"]!.AsArray().Select(row => row!).Single(row =>
        {
            var support = row["geometry"]!;
            return Text(support, "kind") == "plane" && Number(support["origin"]!, "z") == 0 &&
                Math.Abs(Number(support["normal"]!, "z")) == 1 && Number(support["u_axis"]!, "z") == 0;
        });
        var surfaceId = Text(surface, "id");
        var face = model["faces"]!.AsArray().Select(row => row!).Single(row => Text(row, "surface") == surfaceId);
        var faceId = Text(face, "id");
        await CheckCube(CadIrGeometryReader.ReadBodies(unmoved), stock, faceId);

        var geometry = surface["geometry"]!.DeepClone();
        for (var i = 0; i < depth; i++)
        {
            // The near similarity in solidcore-cadir/src/tests.rs is an exact identity on this XY plane.
            geometry = new JsonObject
            {
                ["kind"] = "transformed",
                ["transform"] = new JsonArray(new JsonArray(mirror ? -1 : 1, 0, 0, 0), new JsonArray(0, 1, 0, 0),
                    new JsonArray(0, 0, 1 + 1e-14, 0)),
                ["basis"] = geometry,
            };
        }
        surface["geometry"] = geometry;

        var payload = JsonSerializer.SerializeToUtf8Bytes(json);
        var strict = CadIrGeometryReader.ReadBodies(payload);
        var recovery = CadIrGeometryReader.ReadBodiesRecoveringFaces(payload);
        if (fits)
        {
            await CheckCube(strict, stock, faceId);
            await CheckCube(recovery, stock, faceId);
            return;
        }

        var cause = mirror ? "mirrors" : "placement roundoff";
        await Assert.That(strict.Regions.IsEmpty).IsTrue();
        var failure = strict.Failures.Single();
        await Assert.That(failure.Message).Contains(cause);
        await Assert.That(recovery.Failures.IsEmpty).IsTrue();
        var recovered = recovery.Regions.Single();
        await Assert.That(recovered.FaceOrigins.Contains(faceId)).IsFalse();
        var omission = recovered.OmittedFaces.Single();
        await Assert.That(omission.FaceId).IsEqualTo(faceId);
        await Assert.That(omission.Message).Contains(cause);
        recovered.Record.ValidateTopology(requireMatchingTrimParameters: true);
        var open = BrepConverter.ToKernel(recovered.Record, validateTopology: true);
        await Assert.That((open.Faces.Length, open.Edges.Length, open.Vertices.Length)).IsEqualTo((5, 12, 8));
        await Assert.That(open.IsManifoldSolid).IsFalse();
    }

    private static async Task CheckCube(CadIrGeometryImport result, Brep stock, string faceId)
    {
        await Assert.That(result.Failures.IsEmpty).IsTrue();
        var region = result.Regions.Single();
        await Assert.That(region.OmittedFaces.IsEmpty).IsTrue();
        region.Record.ValidateTopology(requireMatchingTrimParameters: true);
        var imported = BrepConverter.ToKernel(region.Record, validateTopology: true);
        await Assert.That((imported.Faces.Length, imported.Edges.Length, imported.Vertices.Length)).IsEqualTo((6, 12, 8));
        await Assert.That(imported.IsManifoldSolid).IsTrue();
        await Assert.That(imported.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(imported.GetVolume(1e-7)).IsEqualTo(1_000d).Within(1e-5);
        var expected = stock.Vertices.ToArray().Select(vertex => vertex.Point).ToHashSet();
        await Assert.That(expected.SetEquals(imported.Vertices.ToArray().Select(vertex => vertex.Point))).IsTrue();
        var index = region.FaceOrigins.IndexOf(faceId);
        await Assert.That(index).IsGreaterThanOrEqualTo(0);
        var plane = imported.GetFace(new(index)).Plane;
        await Assert.That(plane is { Origin.Z: 0, AxisU.Z: 0, AxisV.Z: 0 }).IsTrue();
    }

    private static string Text(JsonNode node, string key) => node[key]!.GetValue<string>();
    private static double Number(JsonNode node, string key) => node[key]!.GetValue<double>();
}
