using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class BodyTopologyOrderTests
{
    private const string Fixture = "body_topology_order";
    private const string Reference = "TEDTOOLKIT_BODY_TOPOLOGY_ORDER_REFERENCE";

    [Test]
    [Arguments("box", 8d)]
    [Arguments("edge", 16d)]
    [Arguments("point", 16d)]
    [Arguments("apart", 16d)]
    [Arguments("same-shell", 16d)]
    public async Task Should_export_native_contact_pieces_and_import_their_indices(string name, double volume)
    {
        var native = (await SolidCoreReference.ReadObservations(Fixture, Reference))[name];
        var body = await ReadBody(name);

        var (record, order) = BrepConverter.ToRecordWithOrder(body);

        double[] actual =
        [
            record.Faces.Length, record.Edges.Length, record.Vertices.Length,
            order.GetRecordFaces().Count, order.GetRecordEdges().Count, order.GetRecordVertices().Count,
            order.GetEdgePieces().Length,
        ];
        await Assert.That(actual.SequenceEqual(native.Take(actual.Length))).IsTrue().Because($"actual {string.Join(", ", actual)}");
        var position = actual.Length;
        var pieces = order.GetEdgePieces();
        foreach (var centers in pieces.Select(piece => piece.RecordFaces.Select(face => CenterSum(record, face)).Order().ToArray())
                     .OrderBy(values => values[0]))
        {
            await Assert.That(centers.Length).IsEqualTo((int)native[position++]);
            for (var i = 0; i < centers.Length; i++)
                await Assert.That(centers[i]).IsEqualTo(native[position++]).Within(1e-12);
        }
        await Assert.That(position).IsEqualTo(native.Length);

        var faceIndex = order.GetRecordFaces();
        var edgeIndex = order.GetRecordEdges();
        var vertexIndex = order.GetRecordVertices();
        for (var i = 0; i < order.Faces.Length; i++)
            await Assert.That(faceIndex[order.GetFace(i)]).IsEqualTo(i);
        for (var i = 0; i < order.Edges.Length; i++)
        {
            var id = order.GetEdge(i);
            var edge = body.GetEdge(id);
            var entry = record.Edges[i];
            await Assert.That(edgeIndex[id]).IsEqualTo(order.Edges.IndexOf(id));
            await Assert.That(order.GetVertex(entry.StartVertex!.Value)).IsEqualTo(edge.StartVertex!.Value);
            await Assert.That(order.GetVertex(entry.EndVertex!.Value)).IsEqualTo(edge.EndVertex!.Value);
            await Assert.That(entry.Tolerance).IsEqualTo(edge.Tolerance);
        }
        for (var i = 0; i < order.Vertices.Length; i++)
        {
            var id = order.GetVertex(i);
            var point = body.GetVertex(id).Point;
            await Assert.That(vertexIndex[id]).IsEqualTo(order.Vertices.IndexOf(id));
            await Assert.That(record.Vertices[i].Point).IsEqualTo(new Coordinate3(point.X, point.Y, point.Z));
        }
        foreach (var piece in pieces)
        {
            var uses = record.Edges[piece.RecordEdge].Uses!.Value;
            await Assert.That(piece.KernelEdge).IsEqualTo(order.GetEdge(piece.RecordEdge));
            await Assert.That(piece.RecordFaces.SequenceEqual(uses.Select(use => use.Face).Distinct().Order())).IsTrue();
            await Assert.That(piece.RecordFaces.Length).IsEqualTo(2);
        }
        if (!pieces.IsEmpty)
            await Assert.That(pieces.Select(piece => piece.KernelEdge).Distinct().Count()).IsEqualTo(1);

        var portable = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(record))!;
        portable.ValidateTopology(requireMatchingTrimParameters: true);
        var (reopened, importOrder) = BrepConverter.ToKernelWithOrder(portable, validateTopology: true);
        await Assert.That(reopened.Faces.Length).IsEqualTo(record.Faces.Length);
        await Assert.That(importOrder.GetRecordFaces().Count).IsEqualTo(record.Faces.Length);
        await Assert.That(importOrder.GetRecordEdges().Count).IsEqualTo(record.Edges.Length);
        await Assert.That(importOrder.GetRecordVertices().Count).IsEqualTo(record.Vertices.Length);
        await Assert.That(importOrder.GetEdgePieces().IsEmpty).IsTrue();
        await Assert.That(BrepOperations.Measure(portable).Volume).IsEqualTo(volume).Within(1e-9);
    }

    [Test]
    public async Task Should_present_the_original_order_when_contact_splitting_is_disabled()
    {
        var snapshot = await ReadBody("edge");
        var (record, order) = BrepConverter.ToRecordWithOrder(snapshot, splitTouchingSolids: false);

        await Assert.That(JsonSerializer.Serialize(record)).IsEqualTo(
            JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(snapshot)));
        await Assert.That(order.GetEdgePieces().IsEmpty).IsTrue();
        await Assert.That(record.Edges.Count(edge => edge.Uses is { Length: 4 })).IsEqualTo(1);
        await Assert.That(() => order.GetFace(-1)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => order.GetEdge(record.Edges.Length)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => order.GetVertex(int.MaxValue)).Throws<ArgumentOutOfRangeException>();
    }

    [Test]
    public async Task Should_restore_the_archived_same_shell_contact_after_portable_edge_splitting()
    {
        var native = (await SolidCoreReference.ReadObservations(Fixture, Reference))["same-shell"];
        var source = await ReadBody("same-shell");
        var (record, _) = BrepConverter.ToRecordWithOrder(source);
        await Assert.That(record.Edges.Length).IsEqualTo((int)native[1]);

        var (edited, joins) = BrepOperations.GlueSelfTouchingEdges(record);
        await Assert.That(joins).IsEqualTo((int)(native[1] - native[4]));
        await Assert.That(edited.Faces.Length).IsEqualTo((int)native[3]);
        await Assert.That(edited.Edges.Length).IsEqualTo((int)native[4]);
        await Assert.That(edited.Vertices.Length).IsEqualTo((int)native[5]);
        await Assert.That(edited.Edges.Count(edge => edge.Uses is { Length: 4 })).IsEqualTo(1);
        edited.ValidateTopology(requireMatchingTrimParameters: true);
        var restored = BrepConverter.ToKernel(edited, validateTopology: true);
        await Assert.That(restored.GetMaterialCensus()).IsEqualTo(source.GetMaterialCensus());
        await Assert.That(BrepOperations.Measure(edited).Volume).IsEqualTo(16).Within(1e-9);
        var (repeated, count) = BrepOperations.GlueSelfTouchingEdges(edited);
        await Assert.That(count).IsEqualTo(0);
        await Assert.That(ReferenceEquals(repeated, edited)).IsTrue();
    }

    private static async Task<Brep> ReadBody(string name)
    {
        if (name == "box")
            return BrepPrimitives.CreateBox(Frame3d.Identity, 2, 2, 2);
        var (json, _) = name == "same-shell"
            ? await SolidCoreReference.ReadRecord(Fixture, Reference, "same-shell-source")
            : await SolidCoreReference.ReadRecord("record_queries", "TEDTOOLKIT_RECORD_QUERIES_REFERENCE",
                name == "apart" ? "disjoint-body" : $"{name}-body");
        var record = SolidCoreBrepReference.ReadMaterialBody(json, includeRadialUses: true);
        if (name == "point")
        {
            var meeting = Enumerable.Range(0, record.Vertices.Length)
                .Where(i => record.Vertices[i].Point == new Coordinate3(2, 2, 2)).ToArray();
            var (kept, removed) = (meeting[0], meeting[1]);
            int? Map(int? i) => i == removed ? kept : i > removed ? i - 1 : i;
            record = record with
            {
                Vertices = record.Vertices.RemoveAt(removed),
                Edges = [.. record.Edges.Select(edge => edge with { StartVertex = Map(edge.StartVertex), EndVertex = Map(edge.EndVertex) })],
            };
        }
        return BrepConverter.ToKernel(record, validateTopology: true);
    }

    private static double CenterSum(BrepRecord record, int face)
    {
        var indices = record.Faces[face].Loops.SelectMany(loop => record.Loops[loop].Trims)
            .Where(trim => trim.Edge.HasValue).SelectMany(trim =>
            {
                var edge = record.Edges[trim.Edge!.Value];
                return new[] { edge.StartVertex!.Value, edge.EndVertex!.Value };
            });
        return indices.Average(i => record.Vertices[i].Point.X + record.Vertices[i].Point.Y);
    }
}
