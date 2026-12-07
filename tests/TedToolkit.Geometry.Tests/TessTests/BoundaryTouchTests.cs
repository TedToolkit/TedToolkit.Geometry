using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class BoundaryTouchTests
{
    private const double ContactX = 1d / 64;

    [Test]
    public async Task Should_share_the_touching_vertex_between_the_hole_and_the_outer_edge()
    {
        var native = await SolidCoreReference.ReadObservations("mesh_refinement", "TEDTOOLKIT_MESH_REFINEMENT_SOLIDCORE_REFERENCE");
        var mesh = BrepTessellator.TessellateAll(TouchingSheet(), new BrepTessellationOptions(.1));
        var edge = mesh.EdgeVertices[0];
        var contact = mesh.TopologicalVertices[4]!.Value;
        var anchor = native["touching-chords-anchor"];
        await Assert.That(edge.Length).IsEqualTo((int)anchor[0]);
        await Assert.That(edge[(int)anchor[1]]).IsEqualTo(contact);
        await Assert.That(mesh.Vertices[contact].X).IsEqualTo(anchor[2]);
        await Assert.That(mesh.Vertices.Count(point => point == new Coordinate3(ContactX, 0, 0))).IsEqualTo(1);
        await Assert.That(mesh.EdgeVertices[4][0]).IsEqualTo(contact);
        await Assert.That(mesh.EdgeVertices[7][^1]).IsEqualTo(contact);

        var observed = HollowCylinderTests.MeasureMesh(mesh);
        var expected = native["touching-chords-sheet"];
        await Assert.That(observed.OpenEdges).IsEqualTo((int)expected[2]);
        await Assert.That(observed.InvalidEdges).IsEqualTo(0);
        await Assert.That(observed.Euler).IsEqualTo((int)expected[4]);
        await Assert.That(observed.Area).IsEqualTo(expected[5]).Within(1e-12);
        await Assert.That(observed.Area).IsEqualTo(11.996).Within(1e-12);
    }

    [Test]
    public async Task Should_keep_the_contact_sample_on_both_faces_of_a_reversed_shared_edge()
    {
        var mesh = BrepTessellator.TessellateAll(TouchingSheet(joined: true), new BrepTessellationOptions(.1));
        var edge = mesh.EdgeVertices[0];
        var contact = mesh.TopologicalVertices[4]!.Value;
        await Assert.That(edge.Count(vertex => vertex == contact)).IsEqualTo(1);
        await Assert.That(mesh.Vertices[edge[0]].X).IsEqualTo(4);
        for (var i = 1; i < edge.Length; i++)
        {
            var (a, b) = (edge[i - 1], edge[i]);
            var faces = mesh.Triangles.Where(t => Contains(t, a) && Contains(t, b)).Select(t => t.Face).Order().ToArray();
            await Assert.That(faces.AsSpan().SequenceEqual([0, 1])).IsTrue().Because($"shared span {i}");
        }
        var observed = HollowCylinderTests.MeasureMesh(mesh);
        await Assert.That(observed.InvalidEdges).IsEqualTo(0);
        await Assert.That(observed.Area).IsEqualTo(19.996).Within(1e-12);

        static bool Contains(MeshTriangle t, int index) => t.A == index || t.B == index || t.C == index;
    }

    [Test]
    public async Task Should_retain_the_shared_contact_when_local_edge_sizing_is_active()
    {
        var settings = new BrepTessellationOptions(.1)
        {
            MaximumEdgeLengthAt = p => p.X is >= .5 and <= 2.5 ? 1.25 : double.PositiveInfinity,
        };
        var mesh = BrepTessellator.TessellateAll(TouchingSheet(), settings);
        var contact = mesh.TopologicalVertices[4]!.Value;
        var edge = mesh.EdgeVertices[0];
        await Assert.That(edge.Count(vertex => vertex == contact)).IsEqualTo(1);
        for (var i = 1; i < edge.Length; i++)
            await Assert.That(mesh.Vertices[edge[i]].X).IsGreaterThan(mesh.Vertices[edge[i - 1]].X);
        var observed = HollowCylinderTests.MeasureMesh(mesh);
        await Assert.That(observed.InvalidEdges).IsEqualTo(0);
        await Assert.That(observed.Area).IsEqualTo(11.996).Within(1e-12);
    }

    [Test]
    public async Task Should_accept_a_strictly_interior_model_contact_near_either_end()
    {
        const double t = 1d / (1 << 20);
        var a = new Point3d(0, 0, 0);
        var b = new Point3d(1, 0, 0);
        var point = new Point3d(t, 0, 0);

        await Assert.That(BoundaryTouch.TryProject(point, a, b, 0, out var forward, out _)).IsTrue();
        await Assert.That(forward).IsEqualTo(t);
        await Assert.That(BoundaryTouch.TryProject(point, b, a, 0, out var reverse, out _)).IsTrue();
        await Assert.That(reverse).IsEqualTo(1 - t);
        await Assert.That(BoundaryTouch.TryProject(a, a, b, .1, out _, out _)).IsFalse();
        await Assert.That(BoundaryTouch.TryProject(new(t, 0, .01), a, b, .001, out _, out _)).IsFalse();
    }

    [Test]
    public async Task Should_reject_a_pinch_that_reverses_more_than_the_chord_tolerance()
    {
        Point2d[] loop = [new(0, 0), new(4, 0), new(4, 3), new(0, 3), new(2, -.05), new(0, -2)];
        await Assert.That(BoundaryTouch.WouldFoldLoop(loop.Length, 0, 4, .1, Parameter, Position)).IsTrue();
        await Assert.That(BoundaryTouch.WouldFoldLoop(loop.Length, 0, 4, 1, Parameter, Position)).IsFalse();
        Array.Reverse(loop);
        await Assert.That(BoundaryTouch.WouldFoldLoop(loop.Length, 4, 1, .1, Parameter, Position)).IsTrue();

        Point2d Parameter(int i) => loop[i];
        Point3d Position(int i) => new(loop[i].X, loop[i].Y, 0);
    }

    private static BrepRecord TouchingSheet(bool joined = false)
    {
        Coordinate2[] uv = [new(0, 0), new(4, 0), new(4, 3), new(0, 3), new(ContactX, 0),
            new(ContactX - .01, .2), new(ContactX, .4), new(ContactX + .01, .2), new(0, -2), new(4, -2)];
        var points = uv.Select(p => new Coordinate3(p.X, p.Y, 0)).ToArray();
        var (start, end) = joined ? (1, 0) : (0, 1);
        double[] knots = [0, 0, 0, 0, 0, 1, 1, 1, 1, 1];
        Coordinate2[] controls = [uv[0], uv[0], uv[0], uv[0], uv[1]];
        if (joined)
            Array.Reverse(controls);
        // The quartic parameterization slows chord refinement at the contact without bending the edge.
        var curve = new SplineCurveRecord(4, [.. controls.Select(p => new Coordinate3(p.X, p.Y, 0))], [.. knots], []);
        var pcurve = new SplineCurve2dRecord(4, [.. controls], [.. knots]);
        List<EdgeRecord> edges = [new(curve, 0, 1, start, end, false, null)];
        List<LoopRecord> loops = [new([new(0, null, joined, pcurve), AddLine(1, 2), AddLine(2, 3), AddLine(3, 0)]),
            new([AddLine(4, 5), AddLine(5, 6), AddLine(6, 7), AddLine(7, 4)])];
        PlaneSurfaceRecord plane = new(default, new(1, 0, 0), new(0, 1, 0));
        List<FaceRecord> faces = [FaceRecord.FromPlane(plane, new(0, 0, 4, 3), [0, 1])];
        if (joined)
        {
            loops.Add(new([new(0, null, false, pcurve), AddLine(0, 8), AddLine(8, 9), AddLine(9, 1)]));
            faces.Add(FaceRecord.FromPlane(plane, new(0, -2, 4, 0), [2]));
        }
        var record = new BrepRecord(BrepRecord.CurrentVersion,
            [.. points.Take(joined ? 10 : 8).Select(p => new VertexRecord(p, null))], [.. edges], [.. loops], [.. faces],
            [new([.. Enumerable.Range(0, faces.Count).Select(i => new FaceUseRecord(i, false))], [])],
            [new(true, false, [new(0, false)])]);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        return record;

        TrimRecord AddLine(int a, int b)
        {
            var edge = edges.Count;
            edges.Add(new(new SegmentRecord(points[a], points[b]), 0, 1, a, b, false, null));
            return new(edge, null, false, new SplineCurve2dRecord(1, [uv[a], uv[b]], [0, 0, 1, 1]));
        }
    }
}
