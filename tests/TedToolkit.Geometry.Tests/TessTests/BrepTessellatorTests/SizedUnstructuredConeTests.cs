using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Record.Step;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests.BrepTessellatorTests;

internal sealed class SizedUnstructuredConeTests
{
    /// <summary>Keeps the sized rim and seam samples and joins the rational STEP apex through adjacent angular sectors.</summary>
    [Test]
    public async Task Should_fill_the_sized_unstructured_cone_with_its_held_boundary_only()
    {
        var step = File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "Reference", "step_spline_seam.stp"));
        var source = new StepGeometryReader(StepPart21.Parse(step)).ReadSolid(1319);
        source.ValidateTopology(requireMatchingTrimParameters: true);
        var original = JsonSerializer.Serialize(source);
        var wall = Enumerable.Range(0, source.Faces.Length).Single(i => source.Faces[i].Surface is not null);
        var cap = Enumerable.Range(0, source.Faces.Length).Single(i => source.Faces[i].Plane is not null);
        var trims = source.Loops[source.Faces[wall].Loops.Single()].Trims;
        var seam = trims.Where(trim => trim.Edge.HasValue).GroupBy(trim => trim.Edge!.Value)
            .Single(group => group.Count() == 2).Key;
        var options = new BrepTessellationOptions(.015) { UseFaceSizing = true };
        var direct = BrepTessellator.TessellateAll(source, options);
        var prepared = BrepTessellator.Prepare(source, options, includeOpenGeometry: true).Evaluate();
        var structured = BrepTessellator.TessellateAll(source, new BrepTessellationOptions(.015)
        {
            UseFaceSizing = true,
            UseStructuredFaceGrids = true,
        });

        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(original);
        await Assert.That(direct.Vertices.SequenceEqual(prepared.Vertices)).IsTrue();
        await Assert.That(direct.Triangles.SequenceEqual(prepared.Triangles)).IsTrue();
        await Assert.That(SameEdgeSamples(direct, prepared)).IsTrue();
        await Assert.That(SameEdgeSamples(direct, structured)).IsTrue();
        await Assert.That(direct.EdgeSamplingLimits.IsEmpty).IsTrue();
        await Assert.That(direct.EdgeVertices.Select(edge => edge.Length).SequenceEqual([33, 17, 14])).IsTrue();
        await Assert.That(direct.EdgeVertices.SelectMany(edge => edge).Distinct().Count()).IsEqualTo(direct.Vertices.Length);
        await Assert.That(direct.Vertices.Count(point => point is { X: 0, Y: 0, Z: 2 })).IsEqualTo(1);

        var edges = CountSides(direct.Triangles);
        await Assert.That(edges.Values.All(uses => uses == (2, 0))).IsTrue();
        await Assert.That(direct.Vertices.Length - edges.Count + direct.Triangles.Length).IsEqualTo(2);
        await Assert.That(direct.EdgeVertices.All(edge => edge.Zip(edge.Skip(1), Side).All(edges.ContainsKey))).IsTrue();
        var wallSides = CountSides(direct.Triangles.Where(triangle => triangle.Face == wall));
        await Assert.That(direct.EdgeVertices[seam].Zip(direct.EdgeVertices[seam].Skip(1), Side)
            .All(side => wallSides[side] == (2, 0))).IsTrue();
        var maxRimAngle = direct.EdgeVertices.Where((_, edge) => edge != seam)
            .SelectMany(edge => edge.Zip(edge.Skip(1), (a, b) => Azimuth(direct.Vertices[a], direct.Vertices[b]))).Max();
        var farthestWallAngle = direct.Triangles.Where(triangle => triangle.Face == wall).SelectMany(triangle =>
            new[] { (triangle.A, triangle.B), (triangle.B, triangle.C), (triangle.C, triangle.A) })
            .Select(pair => (A: direct.Vertices[pair.Item1], B: direct.Vertices[pair.Item2]))
            .Where(pair => HasAzimuth(pair.A) && HasAzimuth(pair.B))
            .Select(pair => Azimuth(pair.A, pair.B)).Max();
        await Assert.That(farthestWallAngle).IsLessThanOrEqualTo(maxRimAngle + 1e-12);

        var baseArea = direct.Triangles.Where(triangle => triangle.Face == cap).Sum(triangle =>
        {
            var (a, b, c) = (direct.Vertices[triangle.A], direct.Vertices[triangle.B], direct.Vertices[triangle.C]);
            return .5 * Math.Abs((b.X - a.X) * (c.Y - a.Y) - (b.Y - a.Y) * (c.X - a.X));
        });
        await Assert.That(direct.GetSignedVolume()).IsEqualTo(2 * baseArea / 3).Within(1e-11);
        await Assert.That(direct.GetSignedVolume()).IsEqualTo(2 * Math.PI / 3).Within(.005 * (2 * Math.PI / 3));
    }

    /// <summary>Keeps the existing unstructured face fill for a sized cone sector without a paired periodic seam.</summary>
    [Test]
    public async Task Should_keep_the_ordinary_boundary_on_a_sized_cone_sector()
    {
        var source = BrepConverter.ToRecord(BrepPrimitives.CreateCone(Frame3d.Identity, 10, 0, 20, 0, 90));
        var tessellation = new BrepTessellationOptions(.04) { UseFaceSizing = true };
        var mesh = BrepTessellator.TessellateAll(source, tessellation);
        var prepared = BrepTessellator.Prepare(source, tessellation, includeOpenGeometry: true).Evaluate();
        await Assert.That(mesh.Triangles.SequenceEqual(prepared.Triangles)).IsTrue();
        await Assert.That(SameEdgeSamples(mesh, prepared)).IsTrue();
        await Assert.That(mesh.EdgeVertices.SelectMany(edge => edge).Distinct().Count()).IsEqualTo(mesh.Vertices.Length);
        await Assert.That(CountSides(mesh.Triangles).Values.All(uses => uses == (2, 0))).IsTrue();
    }

    private static bool SameEdgeSamples(BrepMesh first, BrepMesh second) => first.EdgeVertices.Length == second.EdgeVertices.Length &&
        first.EdgeVertices.Zip(second.EdgeVertices).All(pair => pair.First.Select(index => first.Vertices[index])
            .SequenceEqual(pair.Second.Select(index => second.Vertices[index])));

    private static Dictionary<(int, int), (int Count, int Direction)> CountSides(IEnumerable<MeshTriangle> triangles)
    {
        var uses = new Dictionary<(int, int), (int Count, int Direction)>();
        foreach (var (a, b, c, _) in triangles)
        {
            Add(a, b);
            Add(b, c);
            Add(c, a);
        }
        return uses;

        void Add(int from, int to)
        {
            var side = Side(from, to);
            var prior = uses.GetValueOrDefault(side);
            uses[side] = (prior.Count + 1, prior.Direction + (from < to ? 1 : -1));
        }
    }

    private static (int, int) Side(int a, int b) => (Math.Min(a, b), Math.Max(a, b));

    private static bool HasAzimuth(TedToolkit.Geometry.Record.Coordinate3 point) => point.X != 0 || point.Y != 0;

    private static double Azimuth(TedToolkit.Geometry.Record.Coordinate3 a, TedToolkit.Geometry.Record.Coordinate3 b) =>
        Math.Abs(Math.Atan2(a.X * b.Y - a.Y * b.X, a.X * b.X + a.Y * b.Y));
}
