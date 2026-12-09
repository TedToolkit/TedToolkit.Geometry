using System.Text.Json;
using System.Text.Json.Nodes;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.CadIr;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class CadIrPlacedCylinderReachTests
{
    private const double Tolerance = 1e-6;
    private const double Height = 10;
    private const string Prefix = "reach:cylinder";

    /// <summary>Checks the radius and origin contributions to the bound of a placed cylindrical wall.</summary>
    [Test]
    [Arguments(0d, 524_288d, true)]
    [Arguments(0d, 1_048_576d, false)]
    [Arguments(0d, 2_097_152d, false)]
    [Arguments(500_000d, 4d, true)]
    [Arguments(1_200_000d, 4d, true)]
    [Arguments(2_000_000d, 4d, false)]
    public async Task Should_hold_a_solved_cylinder_placement_to_its_carrier_reach(double centerX, double radius, bool fits)
    {
        var frame = Frame3d.Identity.Translate(new(centerX, 0, 0));
        var body = BrepPrimitives.CreateCylinder(frame, radius, Height);
        var source = BrepConverter.ToRecordWithRadialUses(body) with { Tolerance = Tolerance };
        var wall = source.Faces.IndexOf(source.Faces.Single(face => face.SurfaceLabel is CylinderSurfaceRecord));
        var wallId = $"{Prefix}:face#{wall}";
        var document = JsonNode.Parse(CadIrGeometryWriter.WriteBody(source, Prefix))!;
        var model = document["model"]!;
        var support = Find(model, "surfaces", Text(Find(model, "faces", wallId), "surface"));
        KeepAnalyticWall(model, support, wallId, centerX, radius);
        if (centerX == 0)
            AuthorPlanarCaps(model, wallId);

        await CheckSolid(CadIrGeometryReader.ReadBodies(JsonSerializer.SerializeToUtf8Bytes(document)), wallId, frame, radius, body);
        var basis = support["geometry"]!.DeepClone();
        support["geometry"] = new JsonObject
        {
            ["kind"] = "transformed", ["basis"] = basis,
            // The pinned near similarity shifts this cylinder's finite axial stations by less than 1e-13 mm.
            ["transform"] = new JsonArray(new JsonArray(1, 0, 0, 0), new JsonArray(0, 1, 0, 0), new JsonArray(0, 0, 1 + 1e-14, 0)),
        };
        var payload = JsonSerializer.SerializeToUtf8Bytes(document);
        var strict = CadIrGeometryReader.ReadBodies(payload);
        var recovery = CadIrGeometryReader.ReadBodiesRecoveringFaces(payload);
        if (fits)
        {
            await CheckSolid(strict, wallId, frame, radius, body);
            await CheckSolid(recovery, wallId, frame, radius, body);
            return;
        }

        await Assert.That(strict.Regions.IsEmpty).IsTrue();
        await Assert.That(strict.Failures.Single().Message).Contains("placement roundoff");
        await Assert.That(recovery.Failures.IsEmpty).IsTrue();
        var region = recovery.Regions.Single();
        var omission = region.OmittedFaces.Single();
        await Assert.That(omission.FaceId).IsEqualTo(wallId);
        await Assert.That(omission.Message).Contains("placement roundoff");
        await Assert.That(region.FaceOrigins.Contains(wallId)).IsFalse();
        region.Record.ValidateTopology(requireMatchingTrimParameters: true);
        var caps = BrepConverter.ToKernel(region.Record, validateTopology: true);
        await Assert.That((caps.Faces.Length, caps.Edges.Length, caps.Vertices.Length)).IsEqualTo((2, 2, 2));
        await Assert.That(caps.IsManifoldSolid).IsFalse();
    }

    private static async Task CheckSolid(CadIrGeometryImport result, string faceId, Frame3d frame, double radius, Brep original)
    {
        await Assert.That(result.Failures.IsEmpty).IsTrue();
        var region = result.Regions.Single();
        await Assert.That(region.OmittedFaces.IsEmpty).IsTrue();
        region.Record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(region.Record, validateTopology: true);
        var index = region.FaceOrigins.IndexOf(faceId);
        await Assert.That(index).IsGreaterThanOrEqualTo(0);
        var wall = region.Record.Faces[index].SurfaceLabel as CylinderSurfaceRecord ??
            throw new InvalidOperationException("The imported wall must retain its exact cylinder label.");
        await Assert.That(wall.Radius).IsEqualTo(radius);
        await Assert.That(wall.Frame.Origin).IsEqualTo(new Coordinate3(frame.Origin.X, frame.Origin.Y, frame.Origin.Z));
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((3, 3, 2));
        await Assert.That(body.IsManifoldSolid).IsTrue();
        var full = body.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(full.IsValid).IsTrue().Because(string.Join(" | ", full.Findings));
        var volume = Math.PI * radius * radius * Height;
        await Assert.That(body.GetVolume(1e-7)).IsEqualTo(volume).Within(volume * 1e-7);
        var points = original.Vertices.ToArray().Select(vertex => vertex.Point).ToHashSet();
        await Assert.That(points.SetEquals(body.Vertices.ToArray().Select(vertex => vertex.Point))).IsTrue();
        await Assert.That(MeasureLift(body)).IsLessThanOrEqualTo(Tolerance);
    }

    private static double MeasureLift(Brep body)
    {
        var gap = 0d;
        for (var index = 0; index < body.Faces.Length; index++)
        {
            var face = body.GetFace(new(index));
            foreach (var loop in face.Loops)
            for (var use = 0; use < body.GetLoop(loop).TrimCount; use++)
            {
                var trim = body.GetLoopTrim(new(new(index), false), loop, use);
                if (trim.Edge is not { } edgeId)
                    return double.PositiveInfinity;
                var edge = body.GetEdge(edgeId);
                for (var step = 0; step <= 16; step++)
                {
                    var fraction = step / 16d;
                    var uv = body.EvaluateParameterTrim(trim with { IsReversed = false }, fraction);
                    var point = face.Plane is { } plane ? plane.Evaluate(uv.X, uv.Y) : face.Surface.Evaluate(uv.X, uv.Y);
                    var held = edge.Curve.Evaluate(edge.Interval.Evaluate(fraction));
                    gap = Math.Max(gap, new Vector3d(point.X - held.X, point.Y - held.Y, point.Z - held.Z).Length);
                }
            }
        }
        return gap;
    }

    private static void KeepAnalyticWall(JsonNode model, JsonObject surface, string faceId, double centerX, double radius)
    {
        if (Text(surface["geometry"]!, "kind") == "cylinder")
            return;
        surface["geometry"] = new JsonObject
        {
            ["kind"] = "cylinder", ["origin"] = Point(centerX, 0, 0), ["axis"] = Point(0, 0, 1),
            ["ref_direction"] = Point(1, 0, 0), ["radius"] = radius,
        };
        foreach (var use in OuterCoedges(model, Find(model, "faces", faceId)))
        {
            if (use["pcurves"] is not JsonArray links || links.Count == 0)
                continue;
            var edge = Find(model, "edges", Text(use, "edge"));
            if (JsonNode.DeepEquals(edge["start"], edge["end"]))
            {
                DropParameterCurves(model, use);
                continue;
            }
            var pcurve = Find(model, "pcurves", Text(links.Single()!, "pcurve"));
            foreach (var pole in pcurve["geometry"]!["poles"]!["points"]!.AsArray())
                pole!["u"] = Number(pole, "u") == 0 ? 0 : Math.Tau;
        }
    }

    private static void AuthorPlanarCaps(JsonNode model, string wallId)
    {
        // Author native plane carriers here so the large-radius rows only test wall placement.
        // The ordinary spline disk chart is a separate UV-recovery path.
        foreach (var face in model["faces"]!.AsArray().OfType<JsonObject>().Where(row => Text(row, "id") != wallId))
        {
            var surface = Find(model, "surfaces", Text(face, "surface"));
            var cap = surface["geometry"]!;
            if (Text(cap, "kind") == "plane")
                continue;
            var z = Number(cap["poles"]!["rows"]![0]![0]!, "z");
            var bottom = z == 0;
            surface["geometry"] = new JsonObject
            {
                ["kind"] = "plane", ["origin"] = Point(0, 0, z), ["normal"] = Point(0, 0, bottom ? -1 : 1),
                ["u_axis"] = bottom ? Point(0, 1, 0) : Point(1, 0, 0),
            };
            foreach (var use in OuterCoedges(model, face))
                DropParameterCurves(model, use);
        }
    }

    private static IEnumerable<JsonObject> OuterCoedges(JsonNode model, JsonNode face)
    {
        var loop = Text(face["loops"]!, "outer");
        return model["coedges"]!.AsArray().OfType<JsonObject>().Where(row => Text(row, "owner_loop") == loop);
    }

    private static void DropParameterCurves(JsonNode model, JsonObject coedge)
    {
        if (coedge["pcurves"] is not JsonArray links)
            return;
        foreach (var link in links)
            model["pcurves"]!.AsArray().Remove(Find(model, "pcurves", Text(link!, "pcurve")));
        coedge.Remove("pcurves");
    }

    private static JsonObject Find(JsonNode model, string table, string id) => model[table]!.AsArray().OfType<JsonObject>()
        .Single(row => Text(row, "id") == id);
    private static string Text(JsonNode node, string key) => node[key]!.GetValue<string>();
    private static double Number(JsonNode node, string key) => node[key]!.GetValue<double>();
    private static JsonObject Point(double x, double y, double z) => new() { ["x"] = x, ["y"] = y, ["z"] = z };
}
