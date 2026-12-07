using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class BrepMeshFacetExportTests
{
    [Test]
    [Arguments("tetrahedron")]
    [Arguments("reversed")]
    [Arguments("translated")]
    [Arguments("balanced-duplicate-faces")]
    [Arguments("missing-index")]
    [Arguments("open-volume")]
    [Arguments("empty-mesh")]
    [Arguments("point-mean")]
    public async Task Should_export_the_positions_and_winding_consumed_by_native_faceted_exchange(string name)
    {
        var (reference, _) = await SolidCoreReference.ReadRecord(
            "facet_source_mesh", "TEDTOOLKIT_FACET_SOURCE_MESH_REFERENCE", name);
        var input = reference.GetProperty("input");
        var positions = input.GetProperty("points").EnumerateArray()
            .Select(p => new Coordinate3(p[0].GetDouble(), p[1].GetDouble(), p[2].GetDouble())).ToArray();
        var triangles = input.GetProperty("triangles").EnumerateArray()
            .Select(t => new FacetTriangleRecord(t[0].GetUInt32(), t[1].GetUInt32(), t[2].GetUInt32())).ToArray();
        var mesh = new BrepMesh([.. positions],
            [.. triangles.Select((t, i) => new MeshTriangle((int)t.A, (int)t.B, (int)t.C, 10 + i % 2))],
            positions.Length > 1 ? [[1, 0]] : [])
        {
            CornerNormals = [.. triangles.Select(_ => new MeshTriangleNormals(new Vector3d(0, 0, 1), null, null))],
        };

        var exported = mesh.ToFacetMeshRecord();

        await Assert.That(exported.Positions.SequenceEqual(positions)).IsTrue();
        await Assert.That(exported.Triangles.SequenceEqual(triangles)).IsTrue();
        var measurements = FacetExchangeOperations.Measure(exported);
        await Assert.That(measurements.SignedVolume).IsEqualTo(reference.GetProperty("volume").GetDouble()).Within(1e-10);
        await Assert.That(measurements.Area).IsEqualTo(reference.GetProperty("area").GetDouble()).Within(1e-10);
        await Assert.That(measurements.IsClosed).IsEqualTo(reference.GetProperty("closed").GetBoolean());
    }

    [Test]
    public async Task Should_export_a_tessellated_box_as_a_closed_facet_mesh()
    {
        var body = BrepConverter.ToRecord(BrepPrimitives.CreateBox(Frame3d.Identity, 2, 3, 4));
        var mesh = BrepTessellator.Tessellate(body);
        var facets = mesh.ToFacetMeshRecord();
        var measurements = FacetExchangeOperations.Measure(facets);

        await Assert.That(facets.Triangles.Length).IsEqualTo(mesh.Triangles.Length);
        await Assert.That(measurements.IsClosed).IsTrue();
        await Assert.That(measurements.SignedVolume).IsEqualTo(24).Within(1e-10);
        await Assert.That(measurements.Area).IsEqualTo(52).Within(1e-10);
    }

    [Test]
    public async Task Should_export_default_buffers_as_empty_and_retain_degenerate_corners()
    {
        var empty = new BrepMesh(default, default, default).ToFacetMeshRecord();
        await Assert.That(empty.Positions.IsEmpty).IsTrue();
        await Assert.That(empty.Triangles.IsEmpty).IsTrue();

        var mesh = new BrepMesh([new(1, 2, 3), new(1, 2, 3)], [new(1, 0, 1, 9)], []);
        var facets = mesh.ToFacetMeshRecord();
        await Assert.That(facets.Positions.Length).IsEqualTo(2);
        await Assert.That(facets.Triangles.Single()).IsEqualTo(new FacetTriangleRecord(1, 0, 1));
    }

    [Test]
    [Arguments(-1, 0, 0)]
    [Arguments(0, -1, 0)]
    [Arguments(0, 0, -1)]
    public async Task Should_refuse_a_negative_vertex_index(int a, int b, int c)
    {
        var mesh = new BrepMesh([new(0, 0, 0)], [new(a, b, c, 0)], []);
        await Assert.That(() => mesh.ToFacetMeshRecord()).Throws<OverflowException>();
    }
}
