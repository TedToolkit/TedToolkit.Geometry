// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts solidcore-cadir/src/tests.rs::a_polylines_chordal_deflection_is_its_edges_tolerance.

using System.Text.Json;
using System.Text.Json.Nodes;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.CadIr;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class CadIrPolylineDeviationTests
{
    /// <summary>Holds a sampled edge's model-space deflection on the edge and its two endpoints.</summary>
    [Test]
    [Arguments(0d, 1d)]
    [Arguments(.05, 1d)]
    [Arguments(1d, 1d)]
    [Arguments(.025, 2d)]
    [Arguments(2d, .25)]
    public async Task Should_hold_the_model_space_deflection_at_the_sampled_edge(double local, double scale)
    {
        var (document, edgeId, start, end, _) = SampledCube(local, scale);
        var bytes = JsonSerializer.SerializeToUtf8Bytes(document);
        var import = CadIrGeometryReader.ReadBodies(bytes);
        await Assert.That(import.Failures.Select(failure => failure.Message).ToArray()).IsEmpty();
        var record = import.Regions.Single().Record;
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That((record.Faces.Length, record.Edges.Length, record.Vertices.Length)).IsEqualTo((6, 12, 8));
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.GetVolume(1e-7)).IsEqualTo(1000).Within(1e-6);
        var selected = ReadSampledEdge(record, start, end);
        var wireCarrier = Find(document["model"]!, "edges", edgeId)["carrier"]!;
        var first = wireCarrier["param_range"]![0]!.GetValue<double>();
        var last = wireCarrier["param_range"]![1]!.GetValue<double>();
        await Assert.That((selected.Start, selected.End, selected.Tolerance)).IsEqualTo((first, last, local * scale));
        var expectedVertices = local > 0 ? 2 : 0;
        await Assert.That(record.Edges.Count(edge => edge.Tolerance > 0)).IsEqualTo(local > 0 ? 1 : 0);
        await Assert.That(record.Vertices.Count(vertex => vertex.Tolerance > 0)).IsEqualTo(expectedVertices);
        await Assert.That(ReadTolerance(record, start)).IsEqualTo(local * scale);
        await Assert.That(ReadTolerance(record, end)).IsEqualTo(local * scale);
    }

    /// <summary>Preserves authored edge and vertex tolerances independently of the declared polyline deflection.</summary>
    [Test]
    public async Task Should_keep_the_greatest_allowance_for_each_entity()
    {
        var (document, edgeId, start, end, _) = SampledCube(.05, 1);
        var model = document["model"]!;
        var edge = Find(model, "edges", edgeId);
        edge["tolerance"] = .2;
        Find(model, "vertices", Text(edge, "start"))["tolerance"] = .12;
        Find(model, "vertices", Text(edge, "end"))["tolerance"] = .005;

        var import = CadIrGeometryReader.ReadBodies(JsonSerializer.SerializeToUtf8Bytes(document));
        await Assert.That(import.Failures.Select(failure => failure.Message).ToArray()).IsEmpty();
        var record = import.Regions.Single().Record;
        await Assert.That(ReadSampledEdge(record, start, end).Tolerance).IsEqualTo(.2);
        await Assert.That(ReadTolerance(record, start)).IsEqualTo(.12);
        await Assert.That(ReadTolerance(record, end)).IsEqualTo(.05);
        await Assert.That(record.Vertices.Count(vertex => vertex.Tolerance > 0)).IsEqualTo(2);
    }

    /// <summary>Compares the cap after multiplying the nested scales together before applying the deflection.</summary>
    [Test]
    [Arguments(.4444444444444445, true, true)]
    [Arguments(.44444444444444453, true, false)]
    [Arguments(.4444444444444445, false, true)]
    [Arguments(.44444444444444453, false, false)]
    public async Task Should_apply_nested_scale_before_testing_the_cap(double local, bool explicitRange, bool admitted)
    {
        var (document, edgeId, start, end, _) = SampledCube(local, 1.5, innerScale: 1.5);
        if (!explicitRange)
            Find(document["model"]!, "edges", edgeId)["carrier"]!.AsObject().Remove("param_range");
        var import = CadIrGeometryReader.ReadBodies(JsonSerializer.SerializeToUtf8Bytes(document));
        if (!admitted)
        {
            await Assert.That(import.Regions.IsEmpty).IsTrue();
            var message = import.Failures.Single().Message;
            await Assert.That(message).Contains(edgeId);
            await Assert.That(message).Contains("chordal deflection");
            return;
        }

        await Assert.That(import.Failures.Select(failure => failure.Message).ToArray()).IsEmpty();
        var record = import.Regions.Single().Record;
        await Assert.That(ReadSampledEdge(record, start, end).Tolerance).IsEqualTo(1);
        await Assert.That(ReadTolerance(record, start)).IsEqualTo(1);
        await Assert.That(ReadTolerance(record, end)).IsEqualTo(1);
    }

    /// <summary>Uses the greater allowance when a solved cache also declares sampled chordal deflection.</summary>
    [Test]
    [Arguments(.02, .07, .07)]
    [Arguments(.04, .03, .08)]
    public async Task Should_combine_the_cache_fit_with_the_placed_chordal_deflection(double local, double cacheFit, double expected)
    {
        var (document, edgeId, start, end, _) = SampledCube(local, 2);
        var model = document["model"]!;
        var carrier = Find(model, "edges", edgeId)["carrier"]!;
        var curve = Find(model, "curves", Text(carrier, "curve"));
        const string construction = "toolkit:polyline-deviation:procedural_curve#0";
        model["procedural_curves"] ??= new JsonArray();
        model["procedural_curves"]!.AsArray().Add(new JsonObject
        {
            ["id"] = construction,
            ["definition"] = new JsonObject { ["kind"] = "exact", ["cache"] = new JsonObject { ["fit_tolerance"] = cacheFit } },
        });
        curve["geometry"] = new JsonObject
        {
            ["kind"] = "procedural", ["construction"] = construction, ["cache"] = curve["geometry"]!.DeepClone(),
        };

        var import = CadIrGeometryReader.ReadBodies(JsonSerializer.SerializeToUtf8Bytes(document));
        await Assert.That(import.Failures.Select(failure => failure.Message).ToArray()).IsEmpty();
        var record = import.Regions.Single().Record;
        await Assert.That(ReadSampledEdge(record, start, end).Tolerance).IsEqualTo(expected);
        await Assert.That(ReadTolerance(record, start)).IsEqualTo(expected);
        await Assert.That(ReadTolerance(record, end)).IsEqualTo(expected);
    }

    /// <summary>Refuses excess model-space deviation and recovers the four unaffected cube faces.</summary>
    [Test]
    [Arguments(2d, 1d)]
    [Arguments(1.0000000000000002, 1d)]
    [Arguments(.75, 2d)]
    public async Task Should_recover_only_the_faces_that_do_not_use_a_polyline_over_the_limit(double local, double scale)
    {
        var (document, edgeId, _, _, incidentFaces) = SampledCube(local, scale);
        var bytes = JsonSerializer.SerializeToUtf8Bytes(document);
        var strict = CadIrGeometryReader.ReadBodies(bytes);
        await Assert.That(strict.Regions.IsEmpty).IsTrue();
        var failure = strict.Failures.Single();
        await Assert.That(failure.Message).Contains(edgeId);
        await Assert.That(failure.Message).Contains("chordal deflection");
        await Assert.That(failure.Message).Contains("more than an edge's tolerance holds");

        var recovered = CadIrGeometryReader.ReadBodiesRecoveringFaces(bytes);
        await Assert.That(recovered.Failures.Select(item => item.Message).ToArray()).IsEmpty();
        var region = recovered.Regions.Single();
        await Assert.That(region.OmittedFaces.Select(face => face.FaceId).ToArray()).IsEquivalentTo(incidentFaces);
        await Assert.That(region.OmittedFaces.All(face => face.Message.Contains(edgeId, StringComparison.Ordinal))).IsTrue();
        var record = region.Record;
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That((record.Faces.Length, record.Edges.Length, record.Vertices.Length)).IsEqualTo((4, 11, 8));
        await Assert.That(BrepConverter.ToKernel(record).IsManifoldSolid).IsFalse();
        await Assert.That(record.Edges.All(edge => edge.Tolerance == 0)).IsTrue();
        await Assert.That(record.Vertices.All(vertex => vertex.Tolerance == 0)).IsTrue();
    }

    private static (JsonNode Document, string Edge, Coordinate3 Start, Coordinate3 End, string[] Faces) SampledCube(double deviation,
        double scale, double innerScale = 1)
    {
        var cube = BrepConverter.ToRecord(BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 10));
        var document = JsonNode.Parse(CadIrGeometryWriter.WriteBody(cube, "toolkit:polyline-deviation"))!;
        var model = document["model"]!;
        var edge = model["edges"]!.AsArray()[0]!;
        var edgeId = Text(edge, "id");
        var start = ReadPoint(model, Text(edge, "start"));
        var end = ReadPoint(model, Text(edge, "end"));
        var carrier = edge["carrier"]!;
        var range = carrier["param_range"]!;
        var curve = Find(model, "curves", Text(carrier, "curve"));
        var worldScale = scale * innerScale;
        JsonObject sampled = new()
        {
            ["kind"] = "polyline", ["chordal_deflection"] = deviation,
            ["samples"] = new JsonObject
            {
                ["kind"] = "parameterized",
                ["vertices"] = new JsonArray(Sample(range[0]!.GetValue<double>(), start, worldScale),
                    Sample(range[1]!.GetValue<double>(), end, worldScale)),
            },
        };
        curve["geometry"] = Place(Place(sampled, innerScale), scale);
        var faces = model["coedges"]!.AsArray().Where(use => Text(use!, "edge") == edgeId)
            .Select(use => Text(Find(model, "loops", Text(use!, "owner_loop")), "face")).Distinct().ToArray();
        return (document, edgeId, start, end, faces);
    }

    private static JsonObject Place(JsonObject basis, double scale) => scale == 1 ? basis : new()
    {
        ["kind"] = "transformed", ["basis"] = basis,
        ["transform"] = new JsonArray(new JsonArray(scale, 0, 0, 0), new JsonArray(0, scale, 0, 0), new JsonArray(0, 0, scale, 0)),
    };

    private static EdgeRecord ReadSampledEdge(BrepRecord record, Coordinate3 start, Coordinate3 end) =>
        record.Edges.Single(edge => edge.StartVertex is int first && edge.EndVertex is int last &&
            (record.Vertices[first].Point == start && record.Vertices[last].Point == end ||
             record.Vertices[first].Point == end && record.Vertices[last].Point == start));

    private static double ReadTolerance(BrepRecord record, Coordinate3 point) =>
        record.Vertices.Single(vertex => vertex.Point == point).Tolerance;

    private static Coordinate3 ReadPoint(JsonNode model, string vertex)
    {
        var point = Find(model, "points", Text(Find(model, "vertices", vertex), "point"))["position"]!;
        return new(point["x"]!.GetValue<double>(), point["y"]!.GetValue<double>(), point["z"]!.GetValue<double>());
    }

    private static JsonObject Sample(double parameter, Coordinate3 point, double scale) => new()
    {
        ["parameter"] = parameter,
        ["point"] = new JsonObject { ["x"] = point.X / scale, ["y"] = point.Y / scale, ["z"] = point.Z / scale },
    };

    private static string Text(JsonNode row, string key) => row[key]!.GetValue<string>();

    private static JsonNode Find(JsonNode model, string table, string id) =>
        model[table]!.AsArray().Single(row => Text(row!, "id") == id)!;
}
