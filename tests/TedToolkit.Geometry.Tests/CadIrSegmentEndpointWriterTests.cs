// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the frustum in solidcore-cadir/src/write/tests.rs::the_kernels_primitives_are_written_on_their_exact_surfaces.

using System.Text.Json.Nodes;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.CadIr;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class CadIrSegmentEndpointWriterTests
{
    private const string Prefix = "toolkit:segment-endpoints";
    private const double StoredTolerance = 1e-12;

    /// <summary>Preserves the frustum seam and its coedge parameters through a strict CADIR round trip.</summary>
    [Test]
    [Arguments("origin", "nurbs")]
    [Arguments("tipped", "line")]
    [Arguments("edge-tolerance", "line")]
    [Arguments("vertex-tolerance", "line")]
    [Arguments("bounded", "nurbs")]
    public async Task Should_preserve_the_modeled_segment_endpoints_and_scaled_range(string placement, string kind)
    {
        var frame = Frame3d.Identity;
        if (placement == "tipped" && !Frame3d.TryCreate(new(3, -7, 5), new(1, 2, 0), new(-2, 1, 4), out frame))
            throw new InvalidOperationException("The frustum test frame is invalid.");
        var source = BrepConverter.ToRecord(BrepPrimitives.CreateCone(frame, 5, 2, 8));
        var seam = Enumerable.Range(0, source.Edges.Length).Single(index => source.Edges[index].Curve is SegmentRecord);
        var wall = Enumerable.Range(0, source.Faces.Length).Single(index => source.Faces[index].SurfaceLabel is ConeSurfaceRecord);
        var original = source.Edges[seam];
        var startVertex = original.StartVertex ?? throw new InvalidOperationException("The seam needs a start vertex.");
        var endVertex = original.EndVertex ?? throw new InvalidOperationException("The seam needs an end vertex.");
        source = placement switch
        {
            "edge-tolerance" => source with { Edges = source.Edges.SetItem(seam, original with { Tolerance = StoredTolerance }) },
            "vertex-tolerance" => source with
            {
                Vertices = source.Vertices.SetItem(endVertex, source.Vertices[endVertex] with { Tolerance = StoredTolerance }),
            },
            "bounded" => BoundSeam(source, seam),
            _ => source,
        };
        source.ValidateTopology(requireMatchingTrimParameters: true);
        var edge = source.Edges[seam];
        var segment = (SegmentRecord)edge.Curve;
        var length = Point(segment.End).OffsetFrom(Point(segment.Start)).Length;
        var first = edge.Start * length;
        var last = edge.End * length;
        var bytes = CadIrGeometryWriter.WriteBody(source, Prefix);
        var model = JsonNode.Parse(bytes)!["model"]!;
        var edgeId = $"{Prefix}:edge#{seam}";
        var wire = Find(model, "edges", edgeId);
        var carrier = wire["carrier"]!;
        await Assert.That(Numbers(carrier["param_range"]!).SequenceEqual(new[] { first, last })).IsTrue();
        var geometry = Find(model, "curves", carrier["curve"]!.GetValue<string>())["geometry"]!;
        await Assert.That(geometry["kind"]!.GetValue<string>()).IsEqualTo(kind);
        await Assert.That(wire["tolerance"]?.GetValue<double>() ?? 0).IsEqualTo(edge.Tolerance);
        if (kind == "nurbs")
        {
            await Assert.That(geometry["degree"]!.GetValue<int>()).IsEqualTo(1);
            await Assert.That(Numbers(geometry["knots"]!).SequenceEqual(new[] { first, first, last, last })).IsTrue();
            var poles = geometry["poles"]!;
            await Assert.That(poles["form"]!.GetValue<string>()).IsEqualTo("polynomial");
            var points = poles["points"]!.AsArray();
            await Assert.That(points.Count).IsEqualTo(2);
            await Assert.That(Point(points[0]!)).IsEqualTo(Point(source.Vertices[startVertex].Point));
            await Assert.That(Point(points[1]!)).IsEqualTo(Point(source.Vertices[endVertex].Point));
        }

        var coedges = model["coedges"]!.AsArray().Where(node => node!["edge"]!.GetValue<string>() == edgeId).ToArray();
        var forward = coedges.Single(coedge => coedge!["sense"]!.GetValue<string>() == "forward")!;
        var reversed = coedges.Single(coedge => coedge!["sense"]!.GetValue<string>() == "reversed")!;
        await Assert.That(coedges.Length).IsEqualTo(2);
        await Assert.That(forward["radial_next"]!.GetValue<string>()).IsEqualTo(reversed["id"]!.GetValue<string>());
        await Assert.That(reversed["radial_next"]!.GetValue<string>()).IsEqualTo(forward["id"]!.GetValue<string>());
        await Assert.That(Numbers(forward["pcurves"]!.AsArray().Single()!["parameter_range"]!)
            .SequenceEqual(new[] { first, last })).IsTrue();
        await Assert.That(Numbers(reversed["pcurves"]!.AsArray().Single()!["parameter_range"]!)
            .SequenceEqual(new[] { last, first })).IsTrue();

        var read = CadIrGeometryReader.ReadBodies(bytes);
        await Assert.That(read.Failures.Select(failure => failure.Message).ToArray()).IsEmpty();
        var region = read.Regions.Single();
        var record = region.Record;
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((3, 3, 2));
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();

        var wallIndex = region.FaceOrigins.IndexOf($"{Prefix}:face#{wall}");
        var restoredSeam = record.Loops[record.Faces[wallIndex].Loops.Single()].Trims
            .GroupBy(trim => trim.Edge).Single(group => group.Count() == 2).Key
            ?? throw new InvalidOperationException("The restored wall needs one paired seam.");
        var restored = record.Edges[restoredSeam];
        await Assert.That((restored.Start, restored.End, restored.Tolerance)).IsEqualTo((first, last, edge.Tolerance));
        await Assert.That(record.Vertices[restored.StartVertex!.Value]).IsEqualTo(source.Vertices[startVertex]);
        await Assert.That(record.Vertices[restored.EndVertex!.Value]).IsEqualTo(source.Vertices[endVertex]);
        var check = body.CheckEdgeGeometry(new(restoredSeam));
        await Assert.That(check.StartGap.GetValueOrDefault(double.NaN)).IsEqualTo(0);
        if (placement is "edge-tolerance" or "vertex-tolerance")
        {
            await Assert.That(check.EndGap.GetValueOrDefault(double.NaN)).IsGreaterThan(0);
            await Assert.That(check.EndGap.GetValueOrDefault(double.NaN)).IsLessThan(StoredTolerance);
        }
        else
            await Assert.That(check.EndGap.GetValueOrDefault(double.NaN)).IsEqualTo(0);
        await Assert.That(body.GetSurfaceArea(1e-7)).IsEqualTo(Math.PI * (29 + 7 * double.Hypot(3, 8))).Within(1e-7);
        await Assert.That(body.GetVolume(1e-7)).IsEqualTo(104 * Math.PI).Within(1e-7);
    }

    private static BrepRecord BoundSeam(BrepRecord source, int seam)
    {
        var edge = source.Edges[seam] with
        {
            Curve = new SegmentRecord(new(6.5, 0, -4), new(0.5, 0, 12)),
            Start = 0.25,
            End = 0.75,
        };
        return source with
        {
            Edges = source.Edges.SetItem(seam, edge),
            Loops = [.. source.Loops.Select(loop => loop with
            {
                Trims = [.. loop.Trims.Select(trim => trim.Edge == seam && trim.ParameterCurve is SegmentRecord uv
                    ? trim with
                    {
                        ParameterCurve = new SplineCurve2dRecord(1, [new(uv.Start.X, uv.Start.Y), new(uv.End.X, uv.End.Y)],
                            [edge.Start, edge.Start, edge.End, edge.End]),
                    }
                    : trim)],
            })],
        };
    }

    private static JsonNode Find(JsonNode model, string table, string id) =>
        model[table]!.AsArray().Single(row => row!["id"]!.GetValue<string>() == id)!;

    private static IEnumerable<double> Numbers(JsonNode array) => array.AsArray().Select(node => node!.GetValue<double>());

    private static Point3d Point(Coordinate3 point) => new(point.X, point.Y, point.Z);

    private static Point3d Point(JsonNode point) => new(point["x"]!.GetValue<double>(), point["y"]!.GetValue<double>(), point["z"]!.GetValue<double>());
}
