using System.Collections.Immutable;
using System.Text.Json;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class FacetMeshReductionTests
{
    [Test]
    [Arguments("plane-grid")]
    [Arguments("odd-target")]
    [Arguments("translated-grid")]
    [Arguments("retained-attributes")]
    [Arguments("protected-normal-seam")]
    [Arguments("existing-triangle-crossing")]
    [Arguments("inward-without-duplicates")]
    [Arguments("inward-duplicate-normalization")]
    [Arguments("degenerate-triangle")]
    public async Task Should_match_the_pinned_persistent_mesh_reduction(string key)
    {
        var input = (await SolidCoreReference.ReadRecord("facet_mesh_reduction",
            "TEDTOOLKIT_FACET_MESH_REDUCTION_REFERENCE", key)).Record;
        var points = input.GetProperty("points").EnumerateArray().Select(ReadPoint);
        var triangles = input.GetProperty("triangles").EnumerateArray().Select(t =>
            new FacetTriangleRecord(t[0].GetUInt32(), t[1].GetUInt32(), t[2].GetUInt32()));
        var mesh = new FacetMeshRecord([.. points], [.. triangles]);
        var sourceNormals = input.GetProperty("normals");
        ImmutableArray<Coordinate3>? normals = sourceNormals.ValueKind == JsonValueKind.Null
            ? null : [.. sourceNormals.EnumerateArray().Select(ReadPoint)];
        var target = input.GetProperty("target").GetInt32();
        var native = input.GetProperty("result");
        var success = FacetExchangeOperations.TryReduceMesh(mesh, target, out var reduced, out var reason, normals);
        await Assert.That(success).IsEqualTo(!native.TryGetProperty("error", out _)).Because(key);
        if (reduced is null)
        {
            await Assert.That(reason).IsEqualTo(FacetMeshReductionRefusalRecord.UncertainTriangle);
            return;
        }
        var record = JsonSerializer.Deserialize<FacetMeshReductionRecord>(JsonSerializer.Serialize(reduced))!;
        await Assert.That(reason).IsEqualTo(FacetMeshReductionRefusalRecord.None);
        await Assert.That(record.IsClosed).IsEqualTo(native.GetProperty("closed").GetBoolean());
        await Assert.That(record.OriginalTriangleCount).IsEqualTo(native.GetProperty("original").GetInt32());
        await Assert.That(record.RemovedDuplicateTriangleCount).IsEqualTo(native.GetProperty("duplicates").GetInt32());
        await Assert.That(record.Mesh.Triangles.Length).IsEqualTo(native.GetProperty("count").GetInt32());
        await Assert.That(record.Mesh.Positions.SequenceEqual(native.GetProperty("positions").EnumerateArray().Select(ReadPoint))).IsTrue().Because(key);
        var expectedTriangles = native.GetProperty("indices").EnumerateArray().Select(i => i.GetUInt32()).Chunk(3)
            .Select(p => new FacetTriangleRecord(p[0], p[1], p[2]));
        await Assert.That(record.Mesh.Triangles.SequenceEqual(expectedTriangles)).IsTrue().Because(key);
        var expectedNormals = native.GetProperty("normals");
        await Assert.That(record.CornerNormals.HasValue).IsEqualTo(expectedNormals.ValueKind != JsonValueKind.Null);
        if (record.CornerNormals is { } attributes)
            await Assert.That(attributes.SequenceEqual(expectedNormals.EnumerateArray().Select(ReadPoint))).IsTrue().Because(key);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_report_uncertain_volume_when_duplicate_removal_requires_closed_mesh_orientation(bool duplicate)
    {
        // SolidCore's mesh_reduce.rs uses four nondegenerate coplanar facets with closed edge incidence.
        var faces = ImmutableArray.Create(new FacetTriangleRecord(0, 2, 1), new FacetTriangleRecord(0, 1, 3),
            new FacetTriangleRecord(0, 3, 2), new FacetTriangleRecord(1, 2, 3));
        var mesh = new FacetMeshRecord([new(0, 0, 0), new(2, 0, 0), new(0, 2, 0), new(.5, .5, 0)],
            duplicate ? faces.Add(faces[0]) : faces);

        var success = FacetExchangeOperations.TryReduceMesh(mesh, 4, out var reduced, out var refusal);

        await Assert.That(success).IsEqualTo(!duplicate);
        if (duplicate)
        {
            await Assert.That(refusal).IsEqualTo(FacetMeshReductionRefusalRecord.UncertainVolume);
            await Assert.That(reduced).IsNull();
            return;
        }
        await Assert.That(refusal).IsEqualTo(FacetMeshReductionRefusalRecord.None);
        await Assert.That(reduced!.IsClosed).IsTrue();
        await Assert.That(reduced.Mesh.Triangles.SequenceEqual(faces)).IsTrue();
    }

    [Test]
    public async Task Should_cancel_even_an_empty_reduction_without_affecting_the_next_call()
    {
        var mesh = new FacetMeshRecord([], []);
        var token = new CancellationToken(canceled: true);
        Action canceled = () => FacetExchangeOperations.TryReduceMesh(mesh, 0, out _, out _, cancellationToken: token);
        await Assert.That(canceled).Throws<OperationCanceledException>();

        var success = FacetExchangeOperations.TryReduceMesh(mesh, 0, out var reduced, out var refusal);
        await Assert.That(success).IsTrue();
        await Assert.That(refusal).IsEqualTo(FacetMeshReductionRefusalRecord.None);
        await Assert.That(reduced!.Mesh.Triangles.Length).IsEqualTo(0);
    }

    [Test]
    public async Task Should_refit_bounds_without_changing_triangle_identifiers()
    {
        var first = new Bounds3d(new(0, 0, 0), new(1, 1, 0));
        var second = new Bounds3d(new(3, 9, 0), new(8, 10, 0));
        var index = new FacetReductionBoundsIndex([first, second], CancellationToken.None);
        await Assert.That(index.AnyOverlap(first, 0, id => id == 0, CancellationToken.None)).IsTrue();
        await Assert.That(index.AnyOverlap(first, 0, id => id == 1, CancellationToken.None)).IsFalse();
        index.Update(0, Bounds3d.Empty);
        index.Update(1, first);
        await Assert.That(index.AnyOverlap(first, 0, id => id == 0, CancellationToken.None)).IsFalse();
        await Assert.That(index.AnyOverlap(first, 0, id => id == 1, CancellationToken.None)).IsTrue();
        await Assert.That(index.AnyOverlap(second, 0, _ => true, CancellationToken.None)).IsFalse();
    }

    [Test]
    public async Task Should_distinguish_shared_edges_from_forbidden_triangle_contacts()
    {
        var first = new FacetReductionTriangle((0, 1, 2), new(0, 0, 0), new(4, 0, 0), new(0, 4, 0));
        var adjacent = new FacetReductionTriangle((1, 0, 3), new(4, 0, 0), new(0, 0, 0), new(4, -4, 0));
        var duplicateSide = adjacent with { C = new(1, 2, 0) };
        var crossing = new FacetReductionTriangle((4, 5, 6), new(1, 1, -1), new(1, 1, 1), new(2, 1, 0));
        var unrelatedContact = new FacetReductionTriangle((7, 8, 9), new(0, 0, 0), new(-1, 0, 0), new(0, -1, 0));
        await Assert.That(FacetReductionContact.Conflicts(first, adjacent)).IsFalse();
        await Assert.That(FacetReductionContact.Conflicts(first, duplicateSide)).IsTrue();
        await Assert.That(FacetReductionContact.Conflicts(first, crossing)).IsTrue();
        await Assert.That(FacetReductionContact.Conflicts(first, unrelatedContact)).IsTrue();
    }

    private static Coordinate3 ReadPoint(JsonElement value) =>
        new(value[0].GetDouble(), value[1].GetDouble(), value[2].GetDouble());
}
