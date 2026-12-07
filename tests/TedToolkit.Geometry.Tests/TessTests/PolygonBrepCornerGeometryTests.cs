using System.Collections.Immutable;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class PolygonBrepCornerGeometryTests
{
    [Test]
    [Arguments("below", .1)]
    [Arguments("within", .001)]
    [Arguments("above", .00001)]
    [Arguments("transform", .001)]
    public async Task Should_match_deviation_updates_for_vertices_exact_radials_and_transforms(string name, double tolerance)
    {
        var source = new PolygonBrep([new(0, 0, 0), new(2, 0, 0), new(2, 1, .02), new(0, 1, 0), new(0, -1, 0), new(0, 0, 1)],
                [new([[0, 1, 2, 3]], Tolerance: tolerance), new([[1, 0, 4]]), new([[0, 1, 5]])], radialOrders: [[0, 7, 4]])
            .WithVertexTolerances([1e-5, 1e-5, 1e-5, .25, 1e-5, 1e-5])
            .WithEdgeUseTolerances([1e-5, 1e-5, .25, 1e-5, 1e-5, 1e-5, 1e-5, 1e-5, 1e-5, 1e-5]);
        var body = name == "transform" ? source.Transform(Transform3d.Identity.Scale(new(2, 3, 4))) : source.WithFaceDeviationTolerances(0);
        var row = (await CurvatureSampleReference.Read())[$"polygon-deviation-{name}"];
        await Assert.That(body.TryGetFaceNormal(0, out var normal)).IsTrue();
        await Compare([normal.MaximumDeviation, .. body.VertexTolerances, .. body.EdgeUseTolerances], row);
        var scale = name == "transform" ? 4 : 1;
        await Assert.That(body.EdgeUseTolerances[2]).IsEqualTo(scale * .25);
        await Assert.That(body.EdgeUseTolerances[4]).IsEqualTo(scale * 1e-5);
        if (name is "within" or "transform")
            await Assert.That(body.EdgeUseTolerances[7]).IsEqualTo(2 * normal.MaximumDeviation);
        await Assert.That(ReferenceEquals(body, body.WithFaceDeviationTolerances(0))).IsTrue();
        await Assert.That(source.EdgeUseTolerances[7]).IsEqualTo(1e-5);
    }

    [Test]
    [Arguments("original")]
    [Arguments("reflect")]
    [Arguments("flatten")]
    [Arguments("collapse")]
    [Arguments("rotate")]
    public async Task Should_preserve_corner_sharing_and_apply_the_oriented_normal_map_once_per_record(string name)
    {
        var source = SourceWithCorners();
        var transform = name switch
        {
            "reflect" => Transform3d.Identity.Scale(new(-2, 3, 4)),
            "flatten" => Transform3d.Identity.Scale(new(2, 3, 0)),
            "collapse" => Transform3d.Identity.Scale(new(0, 0, 2)),
            "rotate" => new Transform3d(new(2, -1, 4), new(0, 0, 1), new(0, 1, 0), new(-1, 0, 0)),
            _ => Transform3d.Identity,
        };
        var updated = source.Copy().Transform(transform);
        var values = new List<double>();
        for (var i = 0; i < updated.CornerData.Length; i++)
        {
            var entry = updated.CornerData[i];
            var parameters = entry.Parameters.GetValueOrDefault();
            values.AddRange([updated.GetCornerDataUseCount(i), entry.Normal.X, entry.Normal.Y, entry.Normal.Z, parameters.X, parameters.Y]);
        }
        foreach (var normal in updated.GetVertexNormals(0))
            values.AddRange([normal.X, normal.Y, normal.Z]);
        await Compare(values, (await CurvatureSampleReference.Read())[$"polygon-corners-{name}"]);
        await Assert.That(updated.EdgeUseCornerDataIndices.SequenceEqual([0, 0, 1])).IsTrue();
        await Assert.That(updated.CornerData[0].IndexValue).IsEqualTo((ulong?)42);
        await Assert.That(updated.CornerData[2]).IsEqualTo(source.CornerData[2]);
    }

    [Test]
    public async Task Should_export_corner_normals_using_the_polygon_loop_occurrences_after_triangulation()
    {
        var body = new PolygonBrep([new(0, 0, 0), new(4, 0, 0), new(4, 4, 0), new(0, 4, 0),
                new(1, 1, 0), new(1, 2, 0), new(2, 1, 0), new(0, 0, -1)],
            [new([[0, 1, 2, 3], [4, 5, 6]], SourceFace: 20), new([[0, 7, 1]], SourceFace: 21)]);
        var directions = ImmutableArray.Create(new PolygonBrepCornerData(new(1, 0, 0)), new(new(0, 2, 0)), new(new(0, 0, 1)));
        var authored = body.WithCornerData(directions, [0, null, null, null, 1, null, null, 2, null, null]);
        var mesh = authored.ToTriangleMesh();
        var roundTrip = PolygonBrep.FromTriangleMesh(mesh).ToTriangleMesh();
        await Assert.That(mesh.Triangles.SequenceEqual(body.ToTriangleMesh().Triangles)).IsTrue();
        await Assert.That(roundTrip.CornerNormals.SequenceEqual(mesh.CornerNormals)).IsTrue();
        await Assert.That(mesh.CornerNormals.Length).IsEqualTo(mesh.Triangles.Length);
        for (var i = 0; i < mesh.Triangles.Length; i++)
        {
            var triangle = mesh.Triangles[i];
            var normals = mesh.CornerNormals[i];
            await Assert.That(normals).IsEqualTo(new MeshTriangleNormals(Expected(triangle.Face, triangle.A),
                Expected(triangle.Face, triangle.B), Expected(triangle.Face, triangle.C)));
        }

        static Vector3d? Expected(int face, int vertex) => (face, vertex) switch
        {
            (20, 0) => new(1, 0, 0),
            (20, 4) => new(0, 1, 0),
            (21, 0) => new(0, 0, 1),
            _ => null,
        };
    }

    [Test]
    public async Task Should_keep_corner_edits_immutable_and_support_shear()
    {
        var source = SourceWithCorners();
        var replaced = source.WithCornerData(source.CornerData, [1, null, 1]).WithVertexNormals(0, []);
        await Assert.That(source.GetCornerDataUseCount(0)).IsEqualTo(2);
        await Assert.That(replaced.GetCornerDataUseCount(0)).IsEqualTo(0);
        await Assert.That(replaced.GetCornerDataUseCount(1)).IsEqualTo(2);
        await Assert.That(replaced.GetVertexNormals(0).IsEmpty).IsTrue();
        await Assert.That(source.GetVertexNormals(0).Length).IsEqualTo(3);

        var x = new Vector3d(1, 0, 1);
        var y = new Vector3d(.25, 1, .5);
        var shear = new Transform3d(default, x, y, new(0, 0, 1));
        var result = source.Transform(shear);
        var zNormal = result.CornerData[1].Normal;
        await Assert.That(zNormal.Length).IsEqualTo(1d).Within(1e-14);
        await Assert.That(zNormal.Dot(x)).IsEqualTo(0d).Within(1e-14);
        await Assert.That(zNormal.Dot(y)).IsEqualTo(0d).Within(1e-14);
        Action invalidLink = () => source.WithCornerData(source.CornerData, [0, -1, null]);
        Action invalidNormal = () => source.WithVertexNormals(0, [new(double.NaN, 0, 0)]);
        await Assert.That(invalidLink).Throws<ArgumentException>();
        await Assert.That(invalidNormal).Throws<ArgumentException>();
    }

    private static PolygonBrep SourceWithCorners() => new PolygonBrep([new(0, 0, 0), new(2, 0, 0), new(0, 1, 0)], [new([[0, 1, 2]])])
        .WithCornerData([new(new(1, 2, 3), new(.25, .75), 42), new(new(0, 0, 1), new(1, 0)), new(new(0, 1, 0), new(5, -3))], [0, 0, 1])
        .WithVertexNormals(0, [new(1, 2, 3), new(1, 0, 0), default]);

    private static async Task Compare(IReadOnlyList<double> actual, double[] expected)
    {
        await Assert.That(actual.Count).IsEqualTo(expected.Length);
        for (var i = 0; i < actual.Count; i++)
            await Assert.That(actual[i]).IsEqualTo(expected[i]).Within(1e-12);
    }
}
