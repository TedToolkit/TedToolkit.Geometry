using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests.BrepTessellatorTests;

internal sealed class ConeApexBoundaryGridTests
{
    /// <summary>Preserves the shared rim and seam samples when the default chart triangulation crosses the welded seam.</summary>
    [Test]
    public async Task Should_fill_the_authored_apex_cone_without_resampling_its_edges()
    {
        var record = BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreateCone(Frame3d.Identity, 10, 0, 20));
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var wall = Enumerable.Range(0, record.Faces.Length).Single(i => record.Faces[i].SurfaceLabel is ConeSurfaceRecord);
        var wallLoop = record.Loops[record.Faces[wall].Loops.Single()];
        var seam = wallLoop.Trims.Where(trim => trim.Edge.HasValue).GroupBy(trim => trim.Edge!.Value)
            .Single(uses => uses.Count() == 2).Key;
        var rim = Enumerable.Range(0, record.Edges.Length).Single(edge => edge != seam);
        var options = new BrepTessellationOptions(.04, maximumEdgeLength: 2);
        var direct = BrepTessellator.TessellateAll(record, options);
        var prepared = BrepTessellator.Prepare(record, options, includeOpenGeometry: true).Evaluate();
        var structured = BrepTessellator.TessellateAll(record, new BrepTessellationOptions(.04, maximumEdgeLength: 2)
            { UseStructuredFaceGrids = true });

        await Assert.That(direct.CountFacesWithTriangles()).IsEqualTo(record.Faces.Length);
        await Assert.That(direct.EdgeVertices.Length).IsEqualTo(record.Edges.Length);
        await Assert.That(SamplePositionsMatch(direct, structured)).IsTrue();
        await Assert.That(SamplePositionsMatch(direct, prepared)).IsTrue();
        await Assert.That(prepared.Triangles.SequenceEqual(direct.Triangles)).IsTrue();
        await Assert.That(prepared.Vertices.SequenceEqual(direct.Vertices)).IsTrue();
        var apex = new Coordinate3(0, 0, 20);
        await Assert.That(direct.Vertices.Count(vertex => vertex == apex)).IsEqualTo(1);
        await Assert.That(direct.EdgeVertices[seam].Any(vertex => direct.Vertices[vertex] == apex)).IsTrue();
        await Assert.That(direct.GetSignedVolume()).IsEqualTo(structured.GetSignedVolume()).Within(1e-8);

        await AssertClosedAndFollowsEdges(direct);
        var wallUses = direct.Triangles.Where(triangle => triangle.Face == wall).SelectMany(triangle => new[]
            { Side(triangle.A, triangle.B), Side(triangle.B, triangle.C), Side(triangle.C, triangle.A) })
            .ToLookup(side => side);
        await Assert.That(EdgeSides(direct.EdgeVertices[seam]).All(side => wallUses[side].Count() == 2)).IsTrue();
        await Assert.That(EdgeSides(direct.EdgeVertices[rim]).All(side => wallUses[side].Count() == 1)).IsTrue();
    }

    /// <summary>Keeps a cone sector with distinct angular edges on its boundary-only meshing path.</summary>
    [Test]
    public async Task Should_fill_a_cone_sector_using_only_its_boundary_samples()
    {
        var body = BrepPrimitives.CreateCone(Frame3d.Identity, 10, 0, 20, 0, 90);
        var record = BrepConverter.ToRecordWithRadialUses(body);
        var mesh = BrepTessellator.TessellateAll(record, new BrepTessellationOptions(.04, maximumEdgeLength: 2));

        await Assert.That(mesh.CountFacesWithTriangles()).IsEqualTo(record.Faces.Length);
        await Assert.That(mesh.EdgeVertices.SelectMany(edge => edge).Distinct().Count()).IsEqualTo(mesh.Vertices.Length);
        await AssertClosedAndFollowsEdges(mesh);
    }

    private static bool SamplePositionsMatch(BrepMesh a, BrepMesh b) => a.EdgeVertices.Length == b.EdgeVertices.Length &&
        a.EdgeVertices.Zip(b.EdgeVertices).All(pair =>
            pair.First.Select(index => a.Vertices[index]).SequenceEqual(pair.Second.Select(index => b.Vertices[index])));

    private static IEnumerable<(int A, int B)> EdgeSides(IEnumerable<int> edge) => edge.Zip(edge.Skip(1), Side);

    private static (int A, int B) Side(int a, int b) => a < b ? (a, b) : (b, a);

    private static async Task AssertClosedAndFollowsEdges(BrepMesh mesh)
    {
        var sides = new Dictionary<(int A, int B), (int Count, int Direction, int Triangle)>();
        var parents = Enumerable.Range(0, mesh.Triangles.Length).ToArray();
        var used = new HashSet<int>();
        for (var i = 0; i < mesh.Triangles.Length; i++)
        {
            var triangle = mesh.Triangles[i];
            Add(triangle.A, triangle.B, i);
            Add(triangle.B, triangle.C, i);
            Add(triangle.C, triangle.A, i);
        }

        await Assert.That(sides.Values.All(side => side is { Count: 2, Direction: 0 })).IsTrue();
        await Assert.That(mesh.EdgeVertices.All(edge => edge.Length >= 2 && EdgeSides(edge).All(sides.ContainsKey))).IsTrue();
        await Assert.That(Enumerable.Range(0, parents.Length).Select(Root).Distinct().Count()).IsEqualTo(1);
        await Assert.That(used.Count - sides.Count + mesh.Triangles.Length).IsEqualTo(2);

        void Add(int a, int b, int triangle)
        {
            used.Add(a);
            var side = Side(a, b);
            var previous = sides.GetValueOrDefault(side);
            if (previous.Count > 0)
                parents[Root(triangle)] = Root(previous.Triangle);
            sides[side] = (previous.Count + 1, previous.Direction + (a < b ? 1 : -1), triangle);
        }

        int Root(int index)
        {
            while (parents[index] != index)
            {
                parents[index] = parents[parents[index]];
                index = parents[index];
            }
            return index;
        }
    }
}
