using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class IndexedPlanarFaceTests
{
    [Test]
    [Arguments("hole", 336d)]
    [Arguments("reverse", 336d)]
    [Arguments("oblique", 336d)]
    [Arguments("two-holes", 375d)]
    [Arguments("bridge-stalled", 326d)]
    [Arguments("reflex", 304d)]
    public async Task Should_keep_the_original_indices_area_and_directed_boundary(string name, double expectedArea)
    {
        var points = SquareWithHole();
        int[] outer = [0, 1, 2, 3];
        int[][] holes = [[4, 5, 6, 7]];
        if (name == "reverse")
        {
            Array.Reverse(outer);
            Array.Reverse(holes[0]);
        }
        if (name == "oblique")
        {
            points = points.Select(p => new Point3d(25 + .6 * p.X, -50 + .8 * p.X, 10 + p.Y)).ToArray();
            Array.Reverse(holes[0]);
        }
        if (name is "two-holes" or "bridge-stalled")
        {
            points = name == "two-holes"
                ? [.. points.Take(4), new(-8, -8, 0), new(-4, -8, 0), new(-4, -4, 0), new(-8, -4, 0),
                    new(3, 3, 0), new(6, 3, 0), new(6, 6, 0), new(3, 6, 0)]
                : [.. points.Take(4), new(-8, -6, 0), new(-2, -6, 0), new(-2, 1, 0), new(-8, 1, 0),
                    new(2, -2, 0), new(6, -2, 0), new(6, 6, 0), new(2, 6, 0)];
            holes = [[4, 5, 6, 7], [8, 9, 10, 11]];
        }
        if (name == "reflex")
        {
            points = [.. points.Take(3), new(4, 10, 0), new(4, -2, 0), new(-4, -2, 0), new(-4, 10, 0), new(-10, 10, 0)];
            outer = [0, 1, 2, 3, 4, 5, 6, 7];
            holes = [];
        }
        var normal = name switch { "reverse" => new Vector3d(0, 0, -1), "oblique" => new(.8, -.6, 0), _ => new(0, 0, 1) };
        var triangles = PlanarMeshTessellator.TriangulateFace(points, outer, holes);
        var expected = (await ReadSolidCore())[$"indexed-planar-{name}"];
        var used = new HashSet<int>();
        var boundary = new Dictionary<(int A, int B), (int Uses, int Direction)>();
        var area = 0d;
        var directedArea = default(Vector3d);
        foreach (var (a, b, c) in triangles)
        {
            var cross = points[b].OffsetFrom(points[a]).Cross(points[c].OffsetFrom(points[a])).Scale(.5);
            await Assert.That(cross.Dot(normal)).IsGreaterThan(0);
            used.UnionWith([a, b, c]);
            area += cross.Length;
            directedArea = directedArea.Add(cross);
            Count(a, b);
            Count(b, c);
            Count(c, a);
        }
        var rim = new HashSet<(int A, int B)>();
        foreach (var ring in holes.Prepend(outer))
            for (var i = 0; i < ring.Length; i++)
            {
                var a = ring[i];
                var b = ring[(i + 1) % ring.Length];
                rim.Add(a < b ? (a, b) : (b, a));
            }
        await Assert.That(boundary.Where(pair => pair.Value.Uses == 1).Select(pair => pair.Key).ToHashSet().SetEquals(rim)).IsTrue();
        await Assert.That(boundary.Where(pair => pair.Value.Uses > 1).All(pair => pair.Value is { Uses: 2, Direction: 0 })).IsTrue();
        await Assert.That(area).IsEqualTo(expectedArea).Within(1e-10);
        if (name == "bridge-stalled")
        {
            await Assert.That(expected[0]).IsEqualTo(0);
            await Assert.That(triangles.Length).IsEqualTo(14);
            await Assert.That(used.Count).IsEqualTo(12);
            return;
        }
        await Assert.That(triangles.Length).IsEqualTo((int)expected[1]);
        await Assert.That(used.Count).IsEqualTo((int)expected[2]);
        await Assert.That(area).IsEqualTo(expected[3]).Within(1e-10);
        await Assert.That(directedArea.Subtract(new(expected[4], expected[5], expected[6])).Length).IsLessThan(1e-10);
        await Assert.That(rim.Count).IsEqualTo((int)expected[7]);

        void Count(int a, int b)
        {
            var key = a < b ? (a, b) : (b, a);
            var (uses, direction) = boundary.GetValueOrDefault(key);
            boundary[key] = (uses + 1, direction + (a < b ? 1 : -1));
        }
    }

    [Test]
    public async Task Should_accept_explicit_closure_and_keep_indices_after_large_translation()
    {
        var points = SquareWithHole();
        var original = PlanarMeshTessellator.TriangulateFace(points, [0, 1, 2, 3], [[4, 5, 6, 7]]);
        var moved = points.Select(p => p with { X = p.X + 1e12, Y = p.Y - 2e12, Z = 3e12 }).ToArray();
        var observed = PlanarMeshTessellator.TriangulateFace(moved, [0, 1, 2, 3, 0], [[4, 5, 6, 7, 4]]);
        await Assert.That(observed.SequenceEqual(original)).IsTrue();
    }

    [Test]
    public async Task Should_refuse_invalid_indices_and_unbridgeable_holes()
    {
        var points = SquareWithHole();
        var expected = await ReadSolidCore();
        foreach (var name in new[] { "invalid-index", "invalid-hole", "invalid-outline", "outside-hole" })
            await Assert.That(expected[$"indexed-planar-{name}"][0]).IsEqualTo(0);
        await Assert.That(() => PlanarMeshTessellator.TriangulateFace(points, [0, 1, 2, 90])).Throws<ArgumentException>();
        await Assert.That(() => PlanarMeshTessellator.TriangulateFace(points, [0, 1, 2, 3], [[4, 5]])).Throws<ArgumentException>();
        await Assert.That(() => PlanarMeshTessellator.TriangulateFace([new(0, 0, 0), new(1, 1, 0), new(2, 2, 0)], [0, 1, 2]))
            .Throws<ArgumentException>();
        for (var i = 4; i < points.Length; i++)
            points[i] = points[i] with { X = points[i].X + 40 };
        await Assert.That(() => PlanarMeshTessellator.TriangulateFace(points, [0, 1, 2, 3], [[4, 5, 6, 7]]))
            .Throws<ArgumentException>();
    }

    private static Point3d[] SquareWithHole() =>
        [new(-10, -10, 0), new(10, -10, 0), new(10, 10, 0), new(-10, 10, 0),
            new(-4, -4, 0), new(4, -4, 0), new(4, 4, 0), new(-4, 4, 0)];

    private static Task<IReadOnlyDictionary<string, double[]>> ReadSolidCore() =>
        SolidCoreReference.ReadObservations("geometric_queries", "TEDTOOLKIT_GEOMETRIC_QUERIES_REFERENCE");
}
