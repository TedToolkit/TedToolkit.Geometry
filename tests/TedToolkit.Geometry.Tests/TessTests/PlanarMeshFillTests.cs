using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class PlanarMeshFillTests
{
    [Test]
    [Arguments("hole", 84d)]
    [Arguments("order", 84d)]
    [Arguments("crossing-holes", 90d)]
    [Arguments("concave", 7d)]
    [Arguments("collinear", 0d)]
    [Arguments("overlap", 20d)]
    [Arguments("abut", 14d)]
    [Arguments("island", 88d)]
    [Arguments("bridge", 92d)]
    [Arguments("point-touch", 8d)]
    [Arguments("coincident", 4d)]
    [Arguments("slanted", 16d)]
    public async Task Should_match_planar_material_and_mesh_incidence(string example, double area)
    {
        var outline = Rectangle(0, 0, 10, 10);
        var hole = Rectangle(3, 3, 7, 7);
        Point2d[] reversed = [outline[3], outline[2], outline[1], outline[0], outline[3]];
        Point2d[][][] input = example switch
        {
            "hole" => [[outline, hole.Reverse().ToArray()]],
            "order" => [[hole, reversed]],
            "crossing-holes" => [[outline, Rectangle(8, 2, 12, 6), Rectangle(9, 4, 11, 8)]],
            "concave" => [[[new(0, 0), new(4, 0), new(4, 1), new(1, 1), new(1, 4), new(0, 4)]]],
            "collinear" => [[[new(0, 0), new(1, 0), new(2, 0)]]],
            "overlap" => [[Rectangle(0, 0, 4, 3)], [Rectangle(2, 1, 6, 4)]],
            "abut" => [[Rectangle(0, 0, 4, 3)], [Rectangle(4, 1, 6, 2)]],
            "island" => [[hole, outline], [Rectangle(4, 4, 6, 6)]],
            "bridge" => [[outline, hole], [Rectangle(4, 2, 6, 8)]],
            "point-touch" => [[Rectangle(0, 0, 2, 2)], [Rectangle(2, 2, 4, 4)]],
            "coincident" => [[Rectangle(0, 0, 2, 2)], [Rectangle(0, 0, 2, 2)]],
            "slanted" => [[[new(0, 0), new(6, 0), new(0, 4)]], [Rectangle(1, 1, 5, 3)]],
            _ => throw new InvalidOperationException(),
        };
        var mesh = input.Length == 1 ? PlanarMeshTessellator.Triangulate(input[0]) :
            PlanarMeshTessellator.TriangulateUnion(input);
        var prefix = input.SelectMany(region => region).SelectMany(loop =>
            loop.Take(loop[0] == loop[^1] ? loop.Length - 1 : loop.Length)).ToArray();
        await Assert.That(mesh.Vertices.Take(prefix.Length).SequenceEqual(prefix)).IsTrue();

        var sides = new Dictionary<(int A, int B), int>();
        var used = new HashSet<int>();
        var measuredArea = 0d;
        foreach (var (a, b, c) in mesh.Triangles)
        {
            var u = mesh.Vertices[b].OffsetFrom(mesh.Vertices[a]);
            var v = mesh.Vertices[c].OffsetFrom(mesh.Vertices[a]);
            var twice = u.X * v.Y - u.Y * v.X;
            await Assert.That(twice).IsGreaterThan(0);
            measuredArea += twice * .5;
            used.UnionWith([a, b, c]);
            Count(a, b);
            Count(b, c);
            Count(c, a);
        }
        var expected = (await ReadSolidCore())[$"planar-mesh-{example}"];
        var length = sides.Where(side => side.Value == 1)
            .Sum(side => mesh.Vertices[side.Key.A].DistanceTo(mesh.Vertices[side.Key.B]));
        await Assert.That(expected[0]).IsEqualTo(1);
        await Assert.That(mesh.Vertices.Length).IsEqualTo((int)expected[1]);
        await Assert.That(used.Select(i => mesh.Vertices[i]).Distinct().Count()).IsEqualTo(used.Count);
        await Assert.That(used.Count).IsEqualTo((int)expected[2]);
        await Assert.That(mesh.Triangles.Length).IsEqualTo((int)expected[3]);
        await Assert.That(used.Count - sides.Count + mesh.Triangles.Length).IsEqualTo((int)expected[4]);
        await Assert.That(measuredArea).IsEqualTo(expected[5]).Within(1e-11);
        await Assert.That(measuredArea).IsEqualTo(area).Within(1e-11);
        await Assert.That(length).IsEqualTo(expected[6]).Within(1e-11);
        await Assert.That(sides.Values.Count(count => count > 2)).IsEqualTo(0);

        void Count(int a, int b)
        {
            var edge = a < b ? (a, b) : (b, a);
            sides[edge] = sides.GetValueOrDefault(edge) + 1;
        }
    }

    [Test]
    public async Task Should_reject_invalid_boundaries_and_empty_regions()
    {
        var native = await ReadSolidCore();
        foreach (var name in new[] { "invalid-short", "invalid-finite", "invalid-empty", "invalid-region" })
            await Assert.That(native[$"planar-mesh-{name}"][0]).IsEqualTo(0);
        await Assert.That(() => PlanarMeshTessellator.Triangulate([[new(0, 0), new(1, 0), new(0, 0)]]))
            .Throws<ArgumentException>();
        await Assert.That(() => PlanarMeshTessellator.Triangulate([[new(0, 0), new(1, 0), new(0, double.PositiveInfinity)]]))
            .Throws<ArgumentException>();
        await Assert.That(() => PlanarMeshTessellator.TriangulateUnion([])).Throws<ArgumentException>();
        await Assert.That(() => PlanarMeshTessellator.TriangulateUnion([[]])).Throws<ArgumentException>();
    }

    private static Point2d[] Rectangle(double x0, double y0, double x1, double y1) =>
        [new(x0, y0), new(x1, y0), new(x1, y1), new(x0, y1)];

    private static Task<IReadOnlyDictionary<string, double[]>> ReadSolidCore() =>
        SolidCoreReference.ReadObservations("geometric_queries", "TEDTOOLKIT_GEOMETRIC_QUERIES_REFERENCE");
}
