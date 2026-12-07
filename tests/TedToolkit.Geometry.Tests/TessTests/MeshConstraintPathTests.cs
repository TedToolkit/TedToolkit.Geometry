using System.Collections.Immutable;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class MeshConstraintPathTests
{
    private static readonly ImmutableArray<Point2d> Corners = [new(0, 0), new(1, 0), new(1, 1), new(0, 1)];
    private static readonly ImmutableArray<PlanarMeshTriangle> Triangles = [new(0, 1, 2), new(0, 2, 3)];
    private static readonly PlanarMesh Square = new(Corners, Triangles);
    private static readonly ImmutableArray<ImmutableArray<Point2d>> Crossings =
        [[new(0, .25), new(1, .25)], [new(.5, 0), new(.5, 1)], [new(0, .75), new(1, .75)]];

    [Test]
    [Arguments("positive")]
    [Arguments("negative")]
    [Arguments("near")]
    [Arguments("overlap")]
    public async Task Should_match_native_paths_and_keep_every_recovered_constraint_as_mesh_sides(string name)
    {
        var native = await ReadNative();
        var clockwise = name == "negative";
        var mesh = clockwise ? Square with { Triangles = [new(0, 2, 1), new(0, 3, 2)] } : Square;
        var paths = name switch
        {
            "near" => [[new(0, .5), new(1, .5)], [new(0, .5 + 1e-12), new(1, .5 + 1e-12)]],
            "overlap" => [[new(.125, .5), new(.875, .5)], [new(.75, .5), new(.25, .5)], [new(.5, .125), new(.5, .875)]],
            _ => Crossings,
        };
        var result = Constrain(mesh, paths);
        var summary = Summarize(result, clockwise);
        await SplineSpaceTests.Match([.. summary, result.Mesh.Vertices.Length, result.Mesh.Triangles.Length], native[name], name);
        await Assert.That(result.Mesh.Vertices.AsSpan(0, mesh.Vertices.Length).SequenceEqual(mesh.Vertices.AsSpan())).IsTrue();
        for (var i = 0; i < paths.Length; i++)
        {
            var embedded = result.Paths[i].Select(index => result.Mesh.Vertices[index]).ToArray();
            await Assert.That(embedded[0]).IsEqualTo(paths[i][0]);
            await Assert.That(embedded[^1]).IsEqualTo(paths[i][^1]);
            await SplineSpaceTests.Match(embedded.SelectMany(p => new[] { p.X, p.Y }).ToArray(), native[$"{name}-{i}"], name);
        }
        if (name == "near")
            await Assert.That(result.Paths[0].Intersect(result.Paths[1]).Any()).IsFalse();
        if (name == "overlap")
            await Assert.That(result.Paths[1].All(result.Paths[0].Contains)).IsTrue();
        if (name is "positive" or "negative")
            await Assert.That(result.Paths[1].Select(id => result.Mesh.Vertices[id]).Contains(new(.5, .75))).IsTrue();
    }

    [Test]
    public async Task Should_match_native_refusals()
    {
        var native = await ReadNative();
        await SplineSpaceTests.Match([
            Refuses(Square with { Vertices = Corners.SetItem(0, new(double.NaN, 0)) }, Crossings),
            Refuses(Square with { Triangles = [new(0, 1, 99)] }, Crossings),
            Refuses(Square, [[new(.5, .5), new(.5, .5)]]),
            Refuses(Square with { Vertices = Corners.SetItem(1, new(1e-100, 0)) }, Crossings),
            Refuses(Square with { Triangles = [new(0, 1, 2), new(0, 3, 2)] }, Crossings),
        ], native["refusals"], "native arrangement refusals");
        await Assert.That(PlanarMeshTessellator.TryConstrainPaths(new(default, Triangles), Crossings.AsSpan(), out _)).IsFalse();
        await Assert.That(PlanarMeshTessellator.TryConstrainPaths(Square with { Triangles = default }, Crossings.AsSpan(), out _)).IsFalse();
        await Assert.That(PlanarMeshTessellator.TryConstrainPaths(Square, [default], out _)).IsFalse();

        static int Refuses(PlanarMesh mesh, ImmutableArray<ImmutableArray<Point2d>> paths) =>
            PlanarMeshTessellator.TryConstrainPaths(mesh, paths.AsSpan(), out _) ? 0 : 1;
    }

    [Test]
    public async Task Should_keep_dense_guide_grids_connected_with_bounded_work()
    {
        const int cells = 20;
        var vertices = ImmutableArray.CreateBuilder<Point2d>();
        var triangles = ImmutableArray.CreateBuilder<PlanarMeshTriangle>();
        for (var y = 0; y <= cells; y++)
        for (var x = 0; x <= cells; x++)
        {
            var a = vertices.Count;
            vertices.Add(new((double)x / cells, (double)y / cells));
            if (x != cells && y != cells)
            {
                triangles.Add(new(a, a + 1, a + cells + 2));
                triangles.Add(new(a, a + cells + 2, a + cells + 1));
            }
        }
        var paths = ImmutableArray.CreateBuilder<ImmutableArray<Point2d>>();
        const int guides = 16;
        for (var y = 0; y <= guides; y++)
        for (var x = 0; x <= guides; x++)
        {
            if (x < guides)
                paths.Add([.. Enumerable.Range(0, 25).Select(i => new Point2d((x + i / 24d) / guides, (double)y / guides))]);
            if (y < guides)
                paths.Add([.. Enumerable.Range(0, 25).Select(i => new Point2d((double)x / guides, (y + i / 24d) / guides))]);
        }
        var mesh = new PlanarMesh(vertices.ToImmutable(), triangles.ToImmutable());
        var result = Constrain(mesh, paths.ToImmutable());
        var native = await ReadNative();
        await SplineSpaceTests.Match(Summarize(result, false), native["grid"], "dense guide invariants");
        await SplineSpaceTests.Match(result.Paths.SelectMany(path =>
        {
            var a = result.Mesh.Vertices[path[0]];
            var b = result.Mesh.Vertices[path[^1]];
            return new[] { a.X, a.Y, b.X, b.Y };
        }).ToArray(), native["grid-endpoints"], "dense guide order");
        await Assert.That(result.Mesh.Vertices.AsSpan(0, mesh.Vertices.Length).SequenceEqual(mesh.Vertices.AsSpan())).IsTrue();
        for (var i = 0; i < paths.Count; i++)
            if (!paths[i].All(point => result.Paths[i].Any(index => result.Mesh.Vertices[index] == point)))
                throw new InvalidOperationException($"Guide {i} lost an exact input station.");
    }

    private static double[] Summarize(ConstrainedPlanarMesh result, bool clockwise)
    {
        var area = 0d;
        var orientation = true;
        var edges = new HashSet<(int A, int B)>();
        foreach (var (a, b, c) in result.Mesh.Triangles)
        {
            var u = result.Mesh.Vertices[b].OffsetFrom(result.Mesh.Vertices[a]);
            var v = result.Mesh.Vertices[c].OffsetFrom(result.Mesh.Vertices[a]);
            var signed = u.Cross(v);
            area += .5 * Math.Abs(signed);
            orientation &= clockwise ? signed < 0 : signed > 0;
            edges.Add(Ordered(a, b));
            edges.Add(Ordered(b, c));
            edges.Add(Ordered(c, a));
        }
        var embedded = result.Paths.All(path => path.Zip(path.Skip(1), Ordered).All(edges.Contains));
        return [area, orientation ? 1 : 0, embedded ? 1 : 0, result.Paths.Length];

        static (int A, int B) Ordered(int a, int b) => a < b ? (a, b) : (b, a);
    }

    private static ConstrainedPlanarMesh Constrain(PlanarMesh mesh, ImmutableArray<ImmutableArray<Point2d>> paths) =>
        PlanarMeshTessellator.TryConstrainPaths(mesh, paths.AsSpan(), out var result) ? result :
            throw new InvalidOperationException("The reference-tested arrangement must produce a constrained mesh.");

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("mesh_constraint_paths", "TEDTOOLKIT_MESH_CONSTRAINT_PATHS_REFERENCE");
}
