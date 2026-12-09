using System.Text.Json;
using System.Text.Json.Nodes;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.CadIr;

namespace TedToolkit.Geometry.Tests;

internal sealed class CadIrDirectInferredLineSpanTests
{
    private const string Prefix = "reach:direct-clock";
    private const double Tolerance = 1e-6;
    private const double Side = .125;

    /// <summary>Uses the native relative span only for an inferred line interval while retaining the held physical edge.</summary>
    [Test]
    [Arguments(35, 1, true)]
    [Arguments(35, -1, true)]
    [Arguments(37, 1, false)]
    [Arguments(37, -1, false)]
    public async Task Should_apply_the_relative_short_span_rule_to_a_direct_inferred_line(int power, int sign, bool fits)
    {
        var stock = BrepPrimitives.CreateBox(Frame3d.Identity, Side, Side, Side);
        var (document, carrier, curve, start, end, owners) = CreateInput(stock, default, new(Side, 0, 0));
        await Assert.That(owners.Count).IsEqualTo(2);
        var direction = start.X == 0 ? 1 : -1;
        var offset = sign * Math.ScaleB(1d, power);
        var clock = new ParameterInterval(offset, offset + Side);
        var origin = start.X - direction * offset;
        curve["geometry"] = Line(new(origin, 0, 0), new(direction, 0, 0));
        await Assert.That((origin + direction) - origin).IsEqualTo((double)direction);
        await Assert.That(origin + direction * clock.Min).IsEqualTo(start.X);
        await Assert.That(origin + direction * clock.Max).IsEqualTo(end.X);
        await Assert.That(clock.Length).IsEqualTo(Side);

        carrier["param_range"] = new JsonArray(clock.Min, clock.Max);
        var explicitBytes = JsonSerializer.SerializeToUtf8Bytes(document);
        await CheckSolid(CadIrGeometryReader.ReadBodies(explicitBytes), stock, start, end, clock);
        await CheckSolid(CadIrGeometryReader.ReadBodiesRecoveringFaces(explicitBytes), stock, start, end, clock);

        carrier.Remove("param_range");
        var inferredBytes = JsonSerializer.SerializeToUtf8Bytes(document);
        var strict = CadIrGeometryReader.ReadBodies(inferredBytes);
        var recovery = CadIrGeometryReader.ReadBodiesRecoveringFaces(inferredBytes);
        if (fits)
        {
            await CheckSolid(strict, stock, start, end, clock);
            await CheckSolid(recovery, stock, start, end, clock);
            return;
        }

        await Assert.That(strict.Regions.IsEmpty).IsTrue();
        var failure = strict.Failures.Single();
        await Assert.That((failure.BodyId, failure.RegionId)).IsEqualTo((Prefix + ":body#0", Prefix + ":region#0"));
        await Assert.That(failure.Message).Contains("degenerate on its represented line");
        await Assert.That(recovery.Failures.IsEmpty).IsTrue();
        var open = recovery.Regions.Single();
        await Assert.That(owners.SetEquals(open.OmittedFaces.Select(omission => omission.FaceId))).IsTrue();
        await Assert.That(open.OmittedFaces.Length).IsEqualTo(2);
        foreach (var omission in open.OmittedFaces)
            await Assert.That(omission.Message).Contains("degenerate on its represented line");
        open.Record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(open.Record, validateTopology: true);
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((4, 11, 8));
        await Assert.That(body.IsManifoldSolid).IsFalse();
        await Assert.That(SameVertices(stock, body)).IsTrue();
        await Assert.That(body.GetSurfaceArea(1e-8)).IsEqualTo(4 * Side * Side).Within(1e-9);
    }

    /// <summary>Uses the world direction that the unplaced line can actually represent when its authored step rounds.</summary>
    [Test]
    public async Task Should_infer_an_exact_level_edge_from_the_represented_unit_step()
    {
        const double y = 1 << 23;
        const double length = 1 << 20;
        var tilt = Math.ScaleB(1d, -31);
        var stock = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(0, y, 0)), length, length, length);
        var (document, carrier, curve, start, end, _) = CreateInput(stock, new(0, y, 0), new(length, y, 0));
        var direction = start.X == 0 ? 1 : -1;
        await Assert.That(y + direction * tilt).IsEqualTo(y);
        await Assert.That(length * tilt).IsGreaterThan(Tolerance);
        curve["geometry"] = Line(new(0, y, 0), new(direction, direction * tilt, 0));
        carrier.Remove("param_range");
        var inferred = JsonSerializer.SerializeToUtf8Bytes(document);
        var clock = direction > 0 ? new ParameterInterval(0, length) : new(-length, 0);
        await CheckSolid(CadIrGeometryReader.ReadBodies(inferred), stock, start, end, clock, length);
        await CheckSolid(CadIrGeometryReader.ReadBodiesRecoveringFaces(inferred), stock, start, end, clock, length);
    }

    private static (JsonNode Document, JsonObject Carrier, JsonObject Curve, Point3d Start, Point3d End, HashSet<string> Owners)
        CreateInput(Brep stock, Point3d a, Point3d b)
    {
        var record = BrepConverter.ToRecordWithRadialUses(stock) with { Tolerance = Tolerance };
        var document = JsonNode.Parse(CadIrGeometryWriter.WriteBody(record, Prefix))!;
        var model = document["model"]!;
        var edge = model["edges"]!.AsArray().OfType<JsonObject>().Single(candidate =>
            Matches(Held(Text(candidate, "start")), Held(Text(candidate, "end")), a, b));
        var carrier = edge["carrier"]!.AsObject();
        var curve = Find(model, "curves", Text(carrier, "curve"));
        var owners = new HashSet<string>(StringComparer.Ordinal);
        foreach (var use in model["coedges"]!.AsArray().OfType<JsonObject>().Where(row => Text(row, "edge") == Text(edge, "id")))
        {
            owners.Add(Text(Find(model, "loops", Text(use, "owner_loop")), "face"));
            if (use["pcurves"] is not JsonArray links)
                continue;
            foreach (var link in links)
                model["pcurves"]!.AsArray().Remove(Find(model, "pcurves", Text(link!, "pcurve")));
            use.Remove("pcurves");
        }
        return (document, carrier, curve, Held(Text(edge, "start")), Held(Text(edge, "end")), owners);

        Point3d Held(string id) => ReadPoint(Find(model, "points", Text(Find(model, "vertices", id), "point"))["position"]!);
    }

    private static async Task CheckSolid(CadIrGeometryImport result, Brep stock, Point3d start, Point3d end,
        ParameterInterval clock, double side = Side)
    {
        await Assert.That(result.Failures.IsEmpty).IsTrue();
        var region = result.Regions.Single();
        await Assert.That(region.OmittedFaces.IsEmpty).IsTrue();
        region.Record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(region.Record, validateTopology: true);
        var full = body.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(full.IsValid).IsTrue().Because(string.Join(" | ", full.Findings));
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((6, 12, 8));
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(SameVertices(stock, body)).IsTrue();
        var target = body.Edges.ToArray().Single(edge => edge.StartVertex is { } first && edge.EndVertex is { } last &&
            Matches(body.GetVertex(first).Point, body.GetVertex(last).Point, start, end));
        await Assert.That(target.Interval).IsEqualTo(clock);
        await Assert.That(target.Curve.Evaluate(clock.Min)).IsEqualTo(start);
        await Assert.That(target.Curve.Evaluate(clock.Max, SplineKnotSide.Left)).IsEqualTo(end);
        var area = 6 * side * side;
        var volume = side * side * side;
        await Assert.That(body.GetSurfaceArea(1e-8)).IsEqualTo(area).Within(area * 1e-8);
        await Assert.That(body.GetVolume(1e-8)).IsEqualTo(volume).Within(volume * 1e-8);
    }

    private static JsonObject Line(Point3d origin, Point3d direction) => new()
    {
        ["kind"] = "line", ["origin"] = Point(origin), ["direction"] = Point(direction),
    };
    private static bool Matches(Point3d a, Point3d b, Point3d start, Point3d end) =>
        (a == start && b == end) || (a == end && b == start);
    private static bool SameVertices(Brep a, Brep b) => a.Vertices.ToArray().Select(vertex => vertex.Point).ToHashSet()
        .SetEquals(b.Vertices.ToArray().Select(vertex => vertex.Point));
    private static JsonObject Find(JsonNode model, string table, string id) => model[table]!.AsArray().OfType<JsonObject>()
        .Single(row => Text(row, "id") == id);
    private static string Text(JsonNode row, string name) => row[name]!.GetValue<string>();
    private static Point3d ReadPoint(JsonNode row) => new(row["x"]!.GetValue<double>(), row["y"]!.GetValue<double>(), row["z"]!.GetValue<double>());
    private static JsonObject Point(Point3d point) => new() { ["x"] = point.X, ["y"] = point.Y, ["z"] = point.Z };
}
