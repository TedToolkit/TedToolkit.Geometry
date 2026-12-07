using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class ThinBoundaryLoopTests
{
    [Test]
    [Arguments(false, 1)]
    [Arguments(true, 1)]
    [Arguments(false, 4)]
    public async Task Should_recover_the_area_of_a_lens_whose_initial_chords_coincide(bool joined, int degree)
    {
        var settings = new BrepTessellationOptions(.1) { MaximumPlanningDegreeOfParallelism = degree };
        var mesh = BrepTessellator.TessellateAll(Lens(joined), settings);
        var native = (await SolidCoreReference.ReadObservations("mesh_refinement", "TEDTOOLKIT_MESH_REFINEMENT_SOLIDCORE_REFERENCE"))["thin-lens"];
        await Assert.That(mesh.EdgeVertices[0].Length).IsEqualTo(3);
        await Assert.That(mesh.EdgeVertices[1].Length).IsEqualTo(3);
        await Assert.That(mesh.Vertices[mesh.EdgeVertices[0][1]].Y).IsEqualTo(-.02).Within(1e-12);
        await Assert.That(mesh.Vertices[mesh.EdgeVertices[1][1]].Y).IsEqualTo(.02).Within(1e-12);
        var geometry = HollowCylinderTests.MeasureMesh(mesh);
        await Assert.That(geometry.InvalidEdges).IsEqualTo(0);
        await Assert.That(geometry.Euler).IsEqualTo(1);
        await Assert.That(geometry.OpenEdges).IsEqualTo(joined ? 5 : (int)native[2]);
        await Assert.That(geometry.Area).IsEqualTo(joined ? 8.04 : native[5]).Within(1e-12);
        await Assert.That(mesh.Triangles.Count(t => t.Face == 0)).IsEqualTo((int)native[1]);
        var edge = mesh.EdgeVertices[1];
        for (var i = 1; i < edge.Length; i++)
        {
            var a = edge[i - 1];
            var b = edge[i];
            var owners = mesh.Triangles.Where(t => Contains(t, a) && Contains(t, b)).Select(t => t.Face).Order().ToArray();
            int[] expected = joined ? [0, 1] : [0];
            await Assert.That(owners.AsSpan().SequenceEqual(expected)).IsTrue();
        }

        static bool Contains(MeshTriangle t, int vertex) => t.A == vertex || t.B == vertex || t.C == vertex;
    }

    private static BrepRecord Lens(bool joined)
    {
        var plane = new PlaneSurfaceRecord(default, new(1, 0, 0), new(0, 1, 0));
        Coordinate3[] p = [new(-2, 0, 0), new(2, 0, 0), new(2, 2, 0), new(-2, 2, 0)];
        double[] knots = [0, 0, 0, 1, 1, 1];
        List<EdgeRecord> edges = [Arc(-.04), Arc(.04)];
        var lower = new TrimRecord(0, null, false, ArcUv(-.04));
        var upper = new TrimRecord(1, null, true, ArcUv(.04));
        List<LoopRecord> loops = [new([lower, upper])];
        List<FaceRecord> faces = [FaceRecord.FromPlane(plane, new(-2, -.04, 2, .04), [0])];
        if (joined)
        {
            loops.Add(new([upper with { IsReversed = false }, Line(1, 2), Line(2, 3), Line(3, 0)]));
            faces.Add(FaceRecord.FromPlane(plane, new(-2, 0, 2, 2), [1]));
        }
        var record = new BrepRecord(BrepRecord.CurrentVersion, [.. p.Take(joined ? 4 : 2).Select(point => new VertexRecord(point, null))],
            [.. edges], [.. loops], [.. faces], [new([.. Enumerable.Range(0, faces.Count).Select(i => new FaceUseRecord(i, false))], [])],
            [new(true, false, [new(0, false)])]);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        return record;

        EdgeRecord Arc(double h) => new(new SplineCurveRecord(2, [p[0], new(0, h, 0), p[1]], [.. knots], []), 0, 1, 0, 1, false, null);
        SplineCurve2dRecord ArcUv(double h) => new(2, [new(-2, 0), new(0, h), new(2, 0)], [.. knots]);

        TrimRecord Line(int a, int b)
        {
            var id = edges.Count;
            edges.Add(new(new SegmentRecord(p[a], p[b]), 0, 1, a, b, false, null));
            return new(id, null, false, new SplineCurve2dRecord(1, [new(p[a].X, p[a].Y), new(p[b].X, p[b].Y)], [0, 0, 1, 1]));
        }
    }
}
