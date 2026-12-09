using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class CombinedExteriorShellExportTests
{
    /// <summary>Exports two touching materials from one exterior shell and keeps the mapping of all copied entities.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_pair_the_merged_exterior_and_split_the_shared_edge(bool reverseExteriorWalk)
    {
        var source = await ReadTouchingBoxes();
        var snapshot = MergeExterior(source, reverseExteriorWalk, flipOneSide: false);
        await Assert.That(snapshot.IsClosedTouchingSolids).IsTrue();
        await Assert.That(snapshot.CheckTopology().Length).IsEqualTo(0);
        var shared = Enumerable.Range(0, snapshot.Edges.Length).Select(i => new BrepEdgeId(i))
            .Single(id => snapshot.GetRadialEdgeUses(id).Length == 4);
        var raw = BrepConverter.ToRecordWithOrder(snapshot, splitTouchingSolids: false).Record;
        await Assert.That(raw.Shells.Length).IsEqualTo(3);
        await Assert.That(() => raw.ValidateTopology(requireMatchingTrimParameters: true)).Throws<ArgumentException>();
        if (reverseExteriorWalk)
        {
            var direct = BrepConverter.ToRecordWithRadialUses(snapshot);
            await Assert.That(direct.Edges[shared.Index].Uses!.Value[0] != raw.Edges[shared.Index].Uses!.Value[0]).IsTrue();
        }

        var (record, order) = BrepConverter.ToRecordWithOrder(snapshot);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var restored = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(record.Shells.Length).IsEqualTo(2);
        await Assert.That((record.Faces.Length, record.Edges.Length, record.Vertices.Length)).IsEqualTo((12, 24, 16));
        await Assert.That(restored.GetMaterialCensus()).IsEqualTo((2, 0));
        await Assert.That(restored.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(restored.GetVolume(1e-8)).IsEqualTo(16d).Within(1e-9);
        await Assert.That(record.GetMaterialRegionContacts().Single().Kind).IsEqualTo(MaterialContactKind.Edge);
        foreach (var owner in record.Regions.Skip(1))
        {
            var inside = owner.Shells.Single();
            var outside = record.Regions[0].Shells.Single(use => use.Shell == inside.Shell);
            await Assert.That(outside.IsReversed).IsEqualTo(!inside.IsReversed);
        }

        var pieces = order.GetEdgePieces();
        await Assert.That(pieces.Length).IsEqualTo(2);
        foreach (var piece in pieces)
        {
            await Assert.That(piece.KernelEdge).IsEqualTo(shared);
            var edge = record.Edges[piece.RecordEdge];
            var geometry = snapshot.GetEdge(shared);
            await Assert.That((edge.Start, edge.End, edge.Tolerance)).IsEqualTo((geometry.Interval.Min, geometry.Interval.Max, geometry.Tolerance));
            await Assert.That(order.GetVertex(edge.StartVertex!.Value)).IsEqualTo(geometry.StartVertex!.Value);
            await Assert.That(order.GetVertex(edge.EndVertex!.Value)).IsEqualTo(geometry.EndVertex!.Value);
            await Assert.That(edge.Uses!.Value.Length).IsEqualTo(2);
        }

        var operationRecord = BrepConverter.ToBooleanResultRecord(snapshot, default);
        await Assert.That(JsonSerializer.Serialize(operationRecord)).IsEqualTo(JsonSerializer.Serialize(record));
    }

    /// <summary>Leaves an exterior with a duplicate effective face side on the existing refusal path.</summary>
    [Test]
    public async Task Should_preserve_refusal_when_an_exterior_side_has_no_complement()
    {
        var source = await ReadTouchingBoxes();
        var malformed = MergeExterior(source, reverseExteriorWalk: false, flipOneSide: true);

        var direct = BrepConverter.ToRecordWithRadialUses(malformed);
        var result = BrepConverter.ToBooleanResultRecord(malformed, default);
        await Assert.That(JsonSerializer.Serialize(result)).IsEqualTo(JsonSerializer.Serialize(direct));
        await Assert.That(() => result.ValidateTopology(requireMatchingTrimParameters: true)).Throws<ArgumentException>();
    }

    private static async Task<Brep> ReadTouchingBoxes()
    {
        var (json, _) = await SolidCoreReference.ReadRecord("record_queries", "TEDTOOLKIT_RECORD_QUERIES_REFERENCE", "edge-body");
        return BrepConverter.ToKernel(SolidCoreBrepReference.ReadMaterialBody(json, includeRadialUses: true), validateTopology: true);
    }

    private static Brep MergeExterior(Brep source, bool reverseExteriorWalk, bool flipOneSide)
    {
        var faces = source.Regions[0].Shells.ToArray().SelectMany(id => source.GetShell(id).Faces.ToArray()).ToArray();
        if (reverseExteriorWalk)
            Array.Reverse(faces);
        if (flipOneSide)
            faces[0] = faces[0] with { IsReversed = !faces[0].IsReversed };

        BrepShell[] shells =
        [
            new(new(0), faces),
            source.GetShell(source.Regions[1].Shells[0]),
            source.GetShell(source.Regions[2].Shells[0]),
        ];
        BrepRegion[] regions = [new(true, [new(0)]), new(false, [new(1)]), new(false, [new(2)])];
        var radial = Enumerable.Range(0, source.Edges.Length).Select(source.GetAuthoredRadialUses).ToArray();
        var merged = new Brep(source.Vertices.ToArray(), source.Edges.ToArray(), source.Loops.ToArray(), source.Faces.ToArray(),
            shells, regions, radial, tolerance: source.Tolerance);
        return reverseExteriorWalk ? merged : merged.ReanchorAuthoredRadialUses(default);
    }
}
