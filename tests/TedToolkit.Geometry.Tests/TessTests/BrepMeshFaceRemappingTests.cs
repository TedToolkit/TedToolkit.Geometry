using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class BrepMeshFaceRemappingTests
{
    /// <summary>Verifies that filtering and relabeling retain winding and each retained triangle's corner normals.</summary>
    [Test]
    public async Task Should_keep_triangle_order_winding_and_normals_when_faces_are_remapped()
    {
        var (reference, _) = await SolidCoreReference.ReadRecord(
            "facet_source_mesh", "TEDTOOLKIT_FACET_SOURCE_MESH_REFERENCE", "tetrahedron");
        var input = reference.GetProperty("input");
        var positions = input.GetProperty("points").EnumerateArray()
            .Select(p => new Coordinate3(p[0].GetDouble(), p[1].GetDouble(), p[2].GetDouble())).ToArray();
        int[] labels = [7, -1, 7, 11];
        var triangles = input.GetProperty("triangles").EnumerateArray()
            .Select((t, i) => new MeshTriangle(t[0].GetInt32(), t[1].GetInt32(), t[2].GetInt32(), labels[i])).ToArray();
        var mesh = new BrepMesh([.. positions], [.. triangles], [[0, 1]])
        {
            CornerNormals =
            [
                new(new Vector3d(1, 0, 0), null, null),
                new(null, new Vector3d(0, 1, 0), null),
                new(null, null, new Vector3d(0, 0, 1)),
                new(new Vector3d(-1, 0, 0), new Vector3d(0, -1, 0), null),
            ],
            EdgeFaces = [[7, -1]],
            TopologicalVertices = [0, null, 1],
            UnmeshedFaces = [new(3, 0, "Source diagnostic")],
        };
        var calls = new List<int>();

        var remapped = mesh.RemapTriangleFaces(face =>
        {
            calls.Add(face);
            return calls.Count switch
            {
                1 => 4,
                2 => null,
                3 => -2,
                _ => 4,
            };
        });

        MeshTriangle[] expected =
        [
            triangles[0] with { Face = 4 },
            triangles[2] with { Face = -2 },
            triangles[3] with { Face = 4 },
        ];
        MeshTriangleNormals[] expectedNormals = [mesh.CornerNormals[0], mesh.CornerNormals[2], mesh.CornerNormals[3]];
        await Assert.That(calls.SequenceEqual(labels)).IsTrue();
        await Assert.That(remapped.Triangles.SequenceEqual(expected)).IsTrue();
        await Assert.That(remapped.CornerNormals.SequenceEqual(expectedNormals)).IsTrue();
        await Assert.That(mesh.Triangles.SequenceEqual(triangles)).IsTrue();
        await Assert.That(remapped.Vertices == mesh.Vertices).IsTrue();
        await Assert.That(remapped.EdgeVertices == mesh.EdgeVertices).IsTrue();
        await Assert.That(remapped.EdgeFaces == mesh.EdgeFaces).IsTrue();
        await Assert.That(remapped.TopologicalVertices == mesh.TopologicalVertices).IsTrue();
        await Assert.That(remapped.UnmeshedFaces == mesh.UnmeshedFaces).IsTrue();
    }

    /// <summary>Verifies that callback failure stops evaluation and leaves the original triangle buffer intact.</summary>
    [Test]
    public async Task Should_leave_the_source_unchanged_when_the_mapping_throws()
    {
        MeshTriangle[] triangles = [new(0, 1, 2, 1), new(0, 2, 1, 2), new(1, 2, 0, 3)];
        var mesh = new BrepMesh([new(0, 0, 0), new(1, 0, 0), new(0, 1, 0)], [.. triangles], []);
        var calls = new List<int>();
        int[] expectedCalls = [1, 2];

        await Assert.That(() => mesh.RemapTriangleFaces(face =>
        {
            calls.Add(face);
            return face == 2 ? throw new FormatException("Unmapped source face.") : 9;
        })).Throws<FormatException>();

        await Assert.That(calls.SequenceEqual(expectedCalls)).IsTrue();
        await Assert.That(mesh.Triangles.SequenceEqual(triangles)).IsTrue();
    }

    /// <summary>Verifies that removing the last triangle empties the corner normals without dropping wire data.</summary>
    [Test]
    public async Task Should_keep_wire_data_when_all_triangles_are_removed()
    {
        var mesh = new BrepMesh([new(0, 0, 0), new(1, 0, 0), new(0, 1, 0)], [new(0, 1, 2, 5)], [[1, 2]])
        {
            CornerNormals = [new(null, new Vector3d(0, 0, 1), null)],
            EdgeFaces = [[5]],
        };

        var remapped = mesh.RemapTriangleFaces(_ => null);

        await Assert.That(remapped.Triangles.IsEmpty).IsTrue();
        await Assert.That(remapped.CornerNormals.IsEmpty).IsTrue();
        await Assert.That(remapped.EdgeVertices == mesh.EdgeVertices).IsTrue();
        await Assert.That(remapped.EdgeFaces == mesh.EdgeFaces).IsTrue();
    }

    /// <summary>Verifies that mapping a mesh without optional normals preserves their original buffer state.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_preserve_an_absent_normal_buffer_when_triangles_are_kept(bool defaultBuffer)
    {
        var mesh = new BrepMesh([new(0, 0, 0), new(1, 0, 0), new(0, 1, 0)], [new(2, 1, 0, 5)], [])
        {
            CornerNormals = defaultBuffer ? default : [],
        };

        var remapped = mesh.RemapTriangleFaces(face => face + 1);

        await Assert.That(remapped.CornerNormals.IsDefaultOrEmpty).IsTrue();
        await Assert.That(remapped.CornerNormals.IsDefault).IsEqualTo(defaultBuffer);
        await Assert.That(remapped.Triangles.Single()).IsEqualTo(new MeshTriangle(2, 1, 0, 6));
    }

    /// <summary>Verifies that an empty or default triangle buffer never invokes the mapping.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_leave_an_empty_triangle_buffer_unchanged(bool defaultBuffer)
    {
        var mesh = new BrepMesh([new(0, 0, 0)], defaultBuffer ? default : [], []);

        var remapped = mesh.RemapTriangleFaces(_ => throw new InvalidOperationException("Unexpected mapping."));

        await Assert.That(remapped.Triangles.IsDefaultOrEmpty).IsTrue();
        await Assert.That(remapped.Triangles.IsDefault).IsEqualTo(defaultBuffer);
        await Assert.That(remapped.Vertices == mesh.Vertices).IsTrue();
    }

    /// <summary>Verifies that mapping cannot proceed with missing or misaligned inputs.</summary>
    [Test]
    public async Task Should_refuse_a_null_mapping_or_misaligned_corner_normals()
    {
        var mesh = new BrepMesh([new(0, 0, 0), new(1, 0, 0), new(0, 1, 0)],
            [new(0, 1, 2, 1), new(0, 2, 1, 2)], [])
        {
            CornerNormals = [default],
        };

        await Assert.That(() => mesh.RemapTriangleFaces(null!)).Throws<ArgumentNullException>();
        var called = false;
        await Assert.That(() => mesh.RemapTriangleFaces(face =>
        {
            called = true;
            return face;
        })).Throws<InvalidOperationException>();
        await Assert.That(called).IsFalse();
    }
}
