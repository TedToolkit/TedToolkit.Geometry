using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class BrepMeshPlacementTests
{
    [Test]
    public async Task Should_place_nurbs_and_revolution_facets_as_the_pinned_plan_does()
    {
        var observations = await ReadSolidCore();
        var original = observations["mesh-placement-original"];
        var expected = observations["mesh-placement-moved"];
        var mesh = new BrepMesh(
            [.. Enumerable.Range(0, 6).Select(i => Position(original, i)), Position(original, 13)],
            [new(0, 1, 2, 0), new(3, 4, 5, 1)], [[0, 6]])
        {
            CornerNormals = [new(Direction(original, 6), Direction(original, 7), Direction(original, 8)),
                new(Direction(original, 9), Direction(original, 10), Direction(original, 11))],
            EdgeFaces = [[0, 1]],
            TopologicalVertices = [0, null, 6],
        };
        var (s, c) = Math.SinCos(.6);
        var placed = mesh.TransformRigid(new(new(5, -2, 7), new(c, s, 0), new(-s, c, 0), new(0, 0, 1)));
        await Assert.That(placed.Triangles == mesh.Triangles).IsTrue();
        await Assert.That(placed.EdgeVertices == mesh.EdgeVertices).IsTrue();
        await Assert.That(placed.EdgeFaces == mesh.EdgeFaces).IsTrue();
        await Assert.That(placed.TopologicalVertices == mesh.TopologicalVertices).IsTrue();
        for (var i = 0; i < 6; i++)
            await ComparePosition(placed.Vertices[i], Position(expected, i));
        var normals = placed.CornerNormals.SelectMany(n => new[] { n.A, n.B, n.C }).ToArray();
        for (var i = 0; i < normals.Length; i++)
            await Assert.That(normals[i]!.Value.Subtract(Direction(expected, i + 6)).Length).IsLessThan(1e-12);
        await ComparePosition(placed.Vertices[placed.EdgeVertices[0][0]], Position(expected, 12));
        await ComparePosition(placed.Vertices[placed.EdgeVertices[0][1]], Position(expected, 13));
    }

    [Test]
    public async Task Should_count_only_valid_triangles_on_faces_in_the_requested_range()
    {
        var mesh = new BrepMesh([new(0, 0, 0), new(1, 0, 0), new(0, 1, 0)],
            [new(0, 1, 9, 0), new(2, 1, 0, 2), new(0, 1, 2, 3), new(0, 1, 7, 3), new(0, 1, 2, 7),
                new(0, 1, 2, -1), new(-1, 1, 2, 4)], []);
        var expected = (await ReadSolidCore())["mesh-placement-coverage"];
        var observed = mesh.GetFacesWithTriangles(5);
        await Assert.That(observed.SequenceEqual(expected.Select(value => value != 0))).IsTrue();
        await Assert.That(mesh.GetFacesWithTriangles(0).IsEmpty).IsTrue();
        await Assert.That(() => mesh.GetFacesWithTriangles(-1)).Throws<ArgumentOutOfRangeException>();
    }

    [Test]
    public async Task Should_preserve_welded_volume_and_require_proper_rigid_motion()
    {
        var record = BrepConverter.ToRecord(BrepPrimitives.CreateBox(Frame3d.Identity, 3, 5, 7));
        var mesh = BrepTessellator.TessellateAll(record, new BrepTessellationOptions(.01) { IncludeCornerNormals = true });
        var rigid = new Transform3d(new(13, 8, -3), new(0, 1, 0), new(0, 0, 1), new(1, 0, 0));
        var placed = mesh.TransformRigid(rigid);
        await Assert.That(placed.GetSurfaceArea()).IsEqualTo(mesh.GetSurfaceArea()).Within(1e-12);
        await Assert.That(placed.GetSignedVolume()).IsEqualTo(mesh.GetSignedVolume()).Within(1e-12);
        await Assert.That(placed.GetFacesWithTriangles(6).All(present => present)).IsTrue();
        await Assert.That(ReferenceEquals(mesh, mesh.TransformRigid(Transform3d.Identity))).IsTrue();
        await Assert.That(() => mesh.TransformRigid(Transform3d.Identity.Scale(new(-1, 1, 1)))).Throws<ArgumentException>();
        await Assert.That(() => mesh.TransformRigid(Transform3d.Identity.Scale(new(1, 2, 1)))).Throws<ArgumentException>();
        await Assert.That(() => mesh.TransformRigid(new Transform3d(default, new(1, 0, 0), new(1, 1, 0), new(0, 0, 1))))
            .Throws<ArgumentException>();
        await Assert.That(() => mesh.TransformRigid(Transform3d.FromRowVectorMatrix(
            [1, 0, 0, .1, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]))).Throws<ArgumentException>();
    }

    private static Coordinate3 Position(double[] values, int i) => new(values[3 * i], values[3 * i + 1], values[3 * i + 2]);
    private static Vector3d Direction(double[] values, int i) => new(values[3 * i], values[3 * i + 1], values[3 * i + 2]);

    private static async Task ComparePosition(Coordinate3 actual, Coordinate3 expected) =>
        await Assert.That(new Point3d(actual.X, actual.Y, actual.Z).OffsetFrom(new(expected.X, expected.Y, expected.Z)).Length)
            .IsLessThan(1e-12);

    private static Task<IReadOnlyDictionary<string, double[]>> ReadSolidCore() =>
        SolidCoreReference.ReadObservations("geometric_queries", "TEDTOOLKIT_GEOMETRIC_QUERIES_REFERENCE");
}
