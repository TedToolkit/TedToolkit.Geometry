using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class BrepMeshMeasuresTests
{
    [Test]
    [Arguments("cube", false)]
    [Arguments("cube-reversed", true)]
    [Arguments("cube-extra", false)]
    [Arguments("tetra", false)]
    [Arguments("tetra-reversed", true)]
    [Arguments("triangle", false)]
    [Arguments("tetra-open", false)]
    public async Task Should_match_polyhedral_integrals_and_radial_incidence(string name, bool reversed)
    {
        var mesh = name.StartsWith("cube", StringComparison.Ordinal) ? Cube() : Tetrahedron();
        if (name == "triangle")
            mesh = new([new(0, 0, 0), new(1, 0, 0), new(0, 1, 0)], [new(0, 1, 2, 0)], []);
        if (name == "tetra-open")
            mesh = mesh with { Triangles = mesh.Triangles.RemoveAt(3) };
        if (name == "cube-extra")
            mesh = mesh with { Triangles = mesh.Triangles.Add(mesh.Triangles[0]).Add(mesh.Triangles[1]) };
        if (reversed)
            mesh = mesh with { Triangles = mesh.Triangles.Select(t => t with { B = t.C, C = t.B }).ToImmutableArray() };
        var origin = name.StartsWith("tetra", StringComparison.Ordinal) ? new Point3d(1, -2, 3) : default;
        var row = (await CurvatureSampleReference.Read())[$"poly-properties-{name}"];
        await Assert.That(mesh.IsManifoldSolid()).IsEqualTo(row[0] != 0);
        await Assert.That(mesh.GetSignedVolume()).IsEqualTo(row[1]).Within(1e-10);
        await Assert.That(mesh.GetSurfaceArea()).IsEqualTo(row[2]).Within(1e-10);
        var found = mesh.TryGetMassProperties(2, origin, out var result);
        await Assert.That(found).IsEqualTo(row[3] != 0);
        if (!found)
        {
            await Assert.That(result).IsEqualTo(default(BrepMassProperties));
            return;
        }
        var center = result.Centroid;
        var inertia = result.MomentsOfInertia;
        var products = result.ProductsOfInertia;
        double[] values = [result.SurfaceArea, result.Volume, result.Mass, center.X, center.Y, center.Z,
            inertia.X, inertia.Y, inertia.Z, products.X, products.Y, products.Z];
        for (var i = 0; i < values.Length; i++)
            await Assert.That(values[i]).IsEqualTo(row[4 + i]).Within(1e-9);
    }

    [Test]
    public async Task Should_measure_the_indexed_mesh_produced_by_tessellation()
    {
        var body = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(1e12, -1e12, 1e12)), 2, 3, 4);
        var origin = new Point3d(1e12 + 1, -1e12 + 1.5, 1e12 + 2);
        var mesh = BrepTessellator.Tessellate(BrepConverter.ToRecord(body));
        await Assert.That(mesh.IsManifoldSolid()).IsTrue();
        await Assert.That(mesh.GetSignedVolume()).IsEqualTo(24).Within(1e-10);
        await Assert.That(mesh.TryGetMassProperties(2, origin, out var mass)).IsTrue();
        await Assert.That(mass.Centroid).IsEqualTo(origin);
        await Assert.That(mass.Mass).IsEqualTo(48).Within(1e-10);
        await Assert.That(mass.SurfaceArea).IsEqualTo(52).Within(1e-10);
        await Assert.That(mass.MomentsOfInertia.Subtract(new(100, 80, 52)).Length).IsLessThan(1e-10);
        await Assert.That(mass.ProductsOfInertia.Length).IsLessThan(1e-10);
    }

    [Test]
    public async Task Should_reject_invalid_triangle_inputs()
    {
        var cube = Cube();
        var invalid = cube with { Triangles = [new(0, 0, 2, 0)] };
        Action repeated = () => invalid.GetSignedVolume();
        await Assert.That(repeated).Throws<ArgumentException>();
        Action invalidDensity = () => cube.TryGetMassProperties(0, default, out _);
        await Assert.That(invalidDensity).Throws<ArgumentOutOfRangeException>();
        var empty = new BrepMesh([], [], []);
        await Assert.That(empty.GetSignedVolume()).IsEqualTo(0);
        await Assert.That(empty.TryGetMassProperties(1, default, out _)).IsFalse();
    }

    private static BrepMesh Tetrahedron() => new(
        [new(9, -7, 5), new(11, -7, 5), new(9, -4, 5), new(9, -7, 9)],
        [new(0, 2, 1, 0), new(0, 1, 3, 1), new(0, 3, 2, 2), new(1, 2, 3, 3)], []);

    private static BrepMesh Cube()
    {
        Coordinate3[] points = [new(0, 0, 0), new(1, 0, 0), new(1, 1, 0), new(0, 1, 0), new(0, 0, 1),
            new(1, 0, 1), new(1, 1, 1), new(0, 1, 1)];
        int[][] faces = [[0, 3, 2, 1], [4, 5, 6, 7], [0, 1, 5, 4], [1, 2, 6, 5], [2, 3, 7, 6], [3, 0, 4, 7]];
        return new([.. points], [.. faces.SelectMany((f, i) => new MeshTriangle[]
        {
            new(f[0], f[1], f[2], i),
            new(f[0], f[2], f[3], i),
        })], []);
    }
}
