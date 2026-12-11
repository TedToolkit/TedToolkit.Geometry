using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class CopyVerticesTests
{
    private static readonly BrepVertexMassAttribute CornerMass = new(2, .1);
    private static readonly BrepVertexMassAttribute IsolatedMass = new(5, .3);

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_copy_independent_point_shells_in_selection_order(bool append)
    {
        var native = await SolidCoreReference.ReadObservations("topology_copy_and_closure", "TEDTOOLKIT_TOPOLOGY_COPY_AND_CLOSURE_REFERENCE");
        var expected = native[append ? "append" : "points"];
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 2, 3, 4);
        var vertices = box.Vertices.ToArray();
        var corner = Array.FindIndex(vertices, vertex => vertex.Point == new Point3d(0, 0, 0));
        vertices[corner] = vertices[corner] with { MassAttribute = CornerMass };
        var solid = new Brep(vertices, box.Edges.ToArray(), box.Loops.ToArray(), box.Faces.ToArray(), box.Shells.ToArray(),
            box.Regions.ToArray(), box.Tolerance);
        var point = new Brep([new(new(-3, 1, 2)) { MassAttribute = IsolatedMass }], [], [], [],
            [new(new(0), [], [], new(0))], [new(true, [new(0)])]);
        var source = BrepStitcher.Compose([solid, point]);
        var isolated = new BrepVertexId(vertices.Length);
        var destination = append ? BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(10, 0, 0)), 2, 3, 4) : null;
        var target = destination is null ? null : BrepConverter.ToRecordWithRadialUses(destination);
        var sourceRecord = BrepConverter.ToRecordWithRadialUses(source);
        var (record, ids) = BrepOperations.CopyVertices(sourceRecord,
            append ? [new(corner), isolated] : [isolated, new(corner), isolated], target);
        var result = BrepConverter.ToKernel(record, validateTopology: true);

        await Assert.That(result.Vertices.Length).IsEqualTo((int)expected[0]);
        await Assert.That(result.Edges.Length).IsEqualTo((int)expected[1]);
        await Assert.That(result.Faces.Length).IsEqualTo((int)expected[2]);
        await Assert.That(result.Regions.Length).IsEqualTo((int)expected[3]);
        await Assert.That(ids.Length).IsEqualTo((int)expected[4]);
        var exteriorShells = result.Regions.ToArray().Single(region => region.IsExterior).Shells.ToArray()
            .Select(id => result.GetShell(id)).Where(shell => shell.Vertex.HasValue).ToArray();
        await Assert.That(exteriorShells.Length).IsEqualTo(ids.Length);

        for (var i = 0; i < ids.Length; i++)
        {
            var start = 5 + 4 * i;
            var copy = result.GetVertex(ids[i]);
            var expectedPoint = new Point3d(expected[start], expected[start + 1], expected[start + 2]);
            await Assert.That(ids[i].Index).IsEqualTo((destination?.Vertices.Length ?? 0) + i);
            await Assert.That(copy.Point).IsEqualTo(expectedPoint);
            await Assert.That(copy.Tolerance).IsEqualTo(expected[start + 3]);
            await Assert.That(copy.MassAttribute).IsEqualTo(expectedPoint == vertices[corner].Point ? CornerMass : IsolatedMass);
            await Assert.That(exteriorShells.Count(shell => shell.Vertex == ids[i])).IsEqualTo(1);
        }
        if (destination is not null)
        {
            await Assert.That(result.GetMaterialCensus()).IsEqualTo(destination.GetMaterialCensus());
            await Assert.That(destination.Vertices.Length).IsEqualTo(8);
            var (same, empty) = BrepOperations.CopyVertices(sourceRecord, [], record);
            await Assert.That(ReferenceEquals(same, record)).IsTrue();
            await Assert.That(empty.Length).IsEqualTo((int)native["empty-selection"][4]);
        }
        await Assert.That(source.Vertices.Length).IsEqualTo(9);
    }

    [Test]
    public async Task Should_reject_invalid_vertex_ids_and_observe_cancellation()
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 2, 3, 4);
        await Assert.That(() => box.CopyVertices([new(0), new(-1)], box)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => box.CopyVertices([new(0)], cancellationToken: new(canceled: true))).Throws<OperationCanceledException>();
        var (empty, ids) = box.CopyVertices([]);
        await Assert.That(ids.IsEmpty && empty.Vertices.IsEmpty).IsTrue();
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_copy_reference_values_into_an_independent_or_shared_snapshot(bool sameSnapshot)
    {
        // SolidCore sweep/topology_sweep/store/merge.rs::copying_vertices_keeps_reference_attributes_and_notifies_the_source_context.
        static Brep PointBody(Point3d point) => new([new(point)], [], [], [],
            [new(new(0), [], [], new(0))], [new(true, [new(0)])]);

        var id = new BrepVertexId(0);
        var point = new Point3d(1, 2, 3);
        var sourceTag = new VertexCopyTag(19);
        var destinationTag = new VertexCopyTag(31);
        var source = new BrepProvenance(PointBody(point)).WithVertex(id, sourceTag);
        var destination = sameSnapshot ? source : new BrepProvenance(PointBody(new(9, 9, 9))).WithVertex(id, destinationTag);
        var expectedDestinationTag = sameSnapshot ? sourceTag : destinationTag;

        var (result, copies) = source.CopyVertices([id, id], destination);
        await Assert.That(result.Body.Vertices.Length).IsEqualTo(3);
        await Assert.That(copies.Length).IsEqualTo(2);
        await Assert.That(copies[0]).IsEqualTo(new BrepVertexId(1));
        await Assert.That(copies[1]).IsEqualTo(new BrepVertexId(2));
        await Assert.That(result.Body.GetVertex(id).Point).IsEqualTo(destination.Body.GetVertex(id).Point);
        await Assert.That(ReferenceEquals(result.GetVertex<VertexCopyTag>(id), expectedDestinationTag)).IsTrue();
        foreach (var copy in copies)
        {
            await Assert.That(result.Body.GetVertex(copy).Point).IsEqualTo(point);
            await Assert.That(ReferenceEquals(result.GetVertex<VertexCopyTag>(copy), sourceTag)).IsTrue();
        }
        BrepConverter.ToRecordWithRadialUses(result.Body).ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(source.Body.Vertices.Length).IsEqualTo(1);
        await Assert.That(destination.Body.Vertices.Length).IsEqualTo(1);
        await Assert.That(ReferenceEquals(source.GetVertex<VertexCopyTag>(id), sourceTag)).IsTrue();
        await Assert.That(ReferenceEquals(destination.GetVertex<VertexCopyTag>(id), expectedDestinationTag)).IsTrue();

        var (detached, detachedIds) = source.CopyVertices([id]);
        await Assert.That(detachedIds[0]).IsEqualTo(id);
        await Assert.That(ReferenceEquals(detached.GetVertex<VertexCopyTag>(id), sourceTag)).IsTrue();
        var (unchanged, empty) = source.CopyVertices([], destination);
        await Assert.That(ReferenceEquals(unchanged, destination) && empty.IsEmpty).IsTrue();
    }

    private sealed record VertexCopyTag(int Value) : IBrepProvenance<VertexCopyTag>
    {
        public static ulong Id => BrepProvenance.FirstApplicationId + 59;

        public VertexCopyTag? Split(VertexCopyTag? child) => throw new InvalidOperationException("Unexpected split rule during copy.");
        public VertexCopyTag? Merge(VertexCopyTag? survivor) => throw new InvalidOperationException("Unexpected merge rule during copy.");
        public VertexCopyTag? Coincident(VertexCopyTag? survivor) => throw new InvalidOperationException("Unexpected coincidence rule during copy.");
    }
}
