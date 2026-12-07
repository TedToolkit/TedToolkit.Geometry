using System.Collections.Immutable;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class PolygonBrepTransformTests
{
    [Test]
    [Arguments("triangle")]
    [Arguments("warped")]
    [Arguments("crossed")]
    [Arguments("collinear")]
    [Arguments("holed")]
    public async Task Should_match_the_area_normal_deviation_and_degeneracy_of_a_polygon(string name)
    {
        var body = Face(name);
        var row = (await CurvatureSampleReference.Read())[$"polygon-face-normal-{name}"];
        await CompareNormal(body, row);
        if (name == "warped")
        {
            Action invalidPlanarGeometry = () => body.GetFaceGeometry(0);
            await Assert.That(invalidPlanarGeometry).Throws<ArgumentException>();
            var translated = body.Transform(Transform3d.Identity.Translate(new(1e12, -1e12, 1e12)));
            await CompareNormal(translated, row);
        }
    }

    [Test]
    [Arguments("rigid")]
    [Arguments("reflect")]
    [Arguments("rotated-scale")]
    [Arguments("flatten")]
    [Arguments("collapse")]
    public async Task Should_map_vertices_and_tolerances_without_reordering_the_winding(string name)
    {
        var source = Face("warped");
        var transform = name switch
        {
            "rigid" => new Transform3d(new(2, -1, 4), new(0, 0, 1), new(0, 1, 0), new(-1, 0, 0)),
            "reflect" => Transform3d.Identity.Scale(new(-2, 3, 4)),
            "rotated-scale" => new Transform3d(new(2, -1, 4), new(0, 0, 2), new(0, .5, 0), new(-3, 0, 0)),
            "flatten" => new Transform3d(default, new(2, 0, 0), new(0, 3, 0), default(Vector3d)),
            _ => new Transform3d(default, default, default, new Vector3d(0, 0, 2)),
        };
        var body = source.Transform(transform);
        var row = (await CurvatureSampleReference.Read())[$"polygon-transform-{name}"];

        await Assert.That(source.EdgeUses.SequenceEqual(body.EdgeUses)).IsTrue();
        await Assert.That(source.Faces[0].Tolerance).IsEqualTo(1e-5);
        await Assert.That(body.Faces[0].Loops[0].SequenceEqual(source.Faces[0].Loops[0])).IsTrue();
        await Assert.That(body.Faces[0].Tolerance).IsEqualTo(row[6]).Within(1e-15);
        for (var i = 0; i < body.Vertices.Length; i++)
        {
            var at = 7 + 3 * i;
            var want = new Point3d(row[at], row[at + 1], row[at + 2]);
            await Assert.That(body.Vertices[i].OffsetFrom(want).Length).IsLessThan(1e-11);
        }
        await CompareNormal(body, row);
    }

    [Test]
    public async Task Should_preserve_a_closed_prisms_indexed_incidence_and_reverse_its_signed_volume()
    {
        var source = PolygonBrepTests.HoledPrism();
        var reflected = source.Transform(Transform3d.Identity.Scale(new(-2, 3, 4)));
        await Assert.That(source.EdgeUses.SequenceEqual(reflected.EdgeUses)).IsTrue();
        await Assert.That(reflected.IsManifoldSolid).IsTrue();
        var mesh = reflected.ToTriangleMesh();
        var row = (await CurvatureSampleReference.Read())["polygon-transform-prism"];
        await Assert.That(mesh.GetSignedVolume()).IsEqualTo(row[0]).Within(1e-10);
        await Assert.That(mesh.GetSignedVolume()).IsEqualTo(-960).Within(1e-10);
        await Assert.That(mesh.TryGetMassProperties(1.5, default, out var mass)).IsTrue();
        double[] actual = [mass.SurfaceArea, mass.Volume, mass.Mass, mass.Centroid.X, mass.Centroid.Y, mass.Centroid.Z,
            mass.MomentsOfInertia.X, mass.MomentsOfInertia.Y, mass.MomentsOfInertia.Z,
            mass.ProductsOfInertia.X, mass.ProductsOfInertia.Y, mass.ProductsOfInertia.Z];
        for (var i = 0; i < actual.Length; i++)
            await Assert.That(actual[i]).IsEqualTo(row[i + 1]).Within(1e-8);
    }

    [Test]
    public async Task Should_handle_shear_and_reject_nonfinite_or_projective_maps()
    {
        var body = Face("warped");
        await Assert.That(ReferenceEquals(body.Transform(Transform3d.Identity), body)).IsTrue();
        var shear = new Transform3d(default, new(1, 0, 0), new(2, 1, 0), new(0, 0, 1));
        var sheared = body.Transform(shear);
        await Assert.That(sheared.Vertices[2]).IsEqualTo(new Point3d(4, 1, .25));
        await Assert.That(sheared.Faces[0].Tolerance).IsEqualTo(1e-5 * Math.Sqrt(7)).Within(1e-15);
        Action nonfinite = () => body.Transform(new(default, new(double.NaN, 0, 0), new(0, 1, 0), new(0, 0, 1)));
        Action overflow = () => body.Transform(new(default, new(double.MaxValue, 0, 0), new(0, 1, 0), new(0, 0, 1)));
        Action projective = () => body.Transform(Transform3d.FromRowVectorMatrix(
            [1, 0, 0, .125, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]));
        await Assert.That(nonfinite).Throws<ArgumentException>();
        await Assert.That(overflow).Throws<ArithmeticException>();
        await Assert.That(projective).Throws<ArgumentException>();
        await Assert.That(body.Vertices[2]).IsEqualTo(new Point3d(2, 1, .25));
    }

    private static async Task CompareNormal(PolygonBrep body, double[] row)
    {
        var found = body.TryGetFaceNormal(0, out var normal);
        await Assert.That(found).IsEqualTo(row[0] == 1);
        if (!found)
        {
            await Assert.That(normal).IsEqualTo(default(PolygonBrepFaceNormal));
            return;
        }
        await Assert.That(normal.IsDegenerate).IsEqualTo(row[1] == 1);
        await Assert.That(normal.Direction.Subtract(new(row[2], row[3], row[4])).Length).IsLessThan(1e-11);
        await Assert.That(normal.MaximumDeviation).IsEqualTo(row[5]).Within(1e-11);
        await Assert.That(normal.Direction.Length).IsEqualTo(1).Within(1e-12);
    }

    private static PolygonBrep Face(string name)
    {
        ImmutableArray<Point3d> points = name switch
        {
            "triangle" => [default, new(1, 0, 0), new(1, 1, 0)],
            "crossed" => [default, new(1, 1, 0), new(0, 1, 0), new(1, 0, 0)],
            "collinear" => [default, new(1, 0, 0), new(2, 0, 0)],
            "holed" => [default, new(4, 0, 0), new(4, 4, .4), new(0, 4, 0),
                new(1, 1, 0), new(1, 3, 0), new(3, 3, .1), new(3, 1, 0)],
            _ => [default, new(2, 0, 0), new(2, 1, .25), new(0, 1, 0)],
        };
        ImmutableArray<ImmutableArray<int>> loops = name switch
        {
            "triangle" or "collinear" => [[0, 1, 2]],
            "holed" => [[0, 1, 2, 3], [4, 5, 6, 7]],
            _ => [[0, 1, 2, 3]],
        };
        return new(points, [new(loops)]);
    }
}
