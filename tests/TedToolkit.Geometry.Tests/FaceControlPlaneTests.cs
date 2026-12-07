using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class FaceControlPlaneTests
{
    private const double Tolerance = 1e-7;
    private static readonly BrepFaceId Wall = new(0);

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_move_an_analytic_wall_and_keep_its_moved_cap_in_plane(bool cone)
    {
        var original = (cone ? BrepPrimitives.CreateCone(Frame3d.Identity, 3, 1, 4) :
            BrepPrimitives.CreateCylinder(Frame3d.Identity, 2, 5)).WithTolerance(Tolerance);
        var name = cone ? "cone" : "cylinder";
        var height = cone ? 4 : 5;
        var delta = cone ? new Vector3d(.25, -.125, 0) : new(.5, 0, 0);
        var record = BrepConverter.ToRecordWithRadialUses(original);
        var oldNet = BrepOperations.GetFaceControlSurface(record, Wall);
        var moved = BrepOperations.MoveFaceControlLines(record, Wall, SurfaceParameterAxis.V, [1], delta);
        var after = BrepConverter.ToKernel(moved);
        var reference = await CurvatureSampleReference.Read();
        var expected = reference[$"face-control-plane-{name}-net"];
        var actual = SurfaceControlNetEditTests.EncodeNet(after.GetFace(Wall).NurbsForm);
        await SurfaceControlNetEditTests.CheckValues(actual[..expected.Length], expected, 2e-12);
        await CheckBody(after, reference[$"face-control-plane-{name}-body"]);
        await CheckTopologyIds(original, after);
        var bottom = FaceAtHeight(original, 0);
        var top = FaceAtHeight(after, height);
        var cap = after.GetFace(top);
        await Assert.That(cap.Plane).IsNotNull();
        var boundary = after.GetLoop(cap.Loops[0]);
        var edge = after.GetEdge(boundary.Edges[0].Edge);
        var guide = boundary.GetTrim(0).ParameterCurve;
        var enclosed = edge.Curve.TryBoundLiftGap(guide, cap.Surface, out var gap, edge.Interval, sufficientBound: Tolerance);
        await Assert.That(enclosed).IsTrue();
        await Assert.That(gap).IsLessThanOrEqualTo(Tolerance);
        await Assert.That(after.GetFace(bottom).NurbsForm.ControlPoints.SequenceEqual(original.GetFace(bottom).NurbsForm.ControlPoints)).IsTrue();
        await Assert.That(BrepOperations.GetFaceControlSurface(record, Wall).Controls.SequenceEqual(oldNet.Controls)).IsTrue();

        await Assert.That(reference[$"face-control-plane-{name}-refusal"][0]).IsEqualTo(1d);
        await Assert.That(() => BrepOperations.MoveFaceControlLines(record, Wall, SurfaceParameterAxis.V, [1], new(0, 0, .5)))
            .Throws<NotSupportedException>().WithMessageMatching("*leaves the plane*");
    }

    [Test]
    public async Task Should_extend_a_straight_edge_between_planar_neighbors_after_a_selected_corner_moves()
    {
        var original = WithPlanarSupports(BrepPrimitives.CreateBox(Frame3d.Identity, 4, 3, 2).WithTolerance(Tolerance));
        var face = FaceAtHeight(original, 2);
        var from = new Point3d(4, 3, 2);
        var to = new Point3d(4, 3, 3);
        var controls = original.GetFaceControlSurface(face);
        var index = controls.ControlPoints.IndexOf(from);
        await Assert.That(index).IsGreaterThanOrEqualTo(0);
        var move = new SurfaceControlPointMove(new(index / controls.ControlPointCountV, index % controls.ControlPointCountV), to);
        var record = BrepConverter.ToRecordWithRadialUses(original);
        var after = BrepConverter.ToKernel(BrepOperations.SetFaceControlPoints(record, face, [move]));
        var reference = await CurvatureSampleReference.Read();
        await CheckBody(after, reference["face-control-plane-box-body"]);
        await CheckTopologyIds(original, after);
        var extended = after.Edges.ToArray().Single(edge =>
        {
            var start = after.GetVertex(edge.StartVertex!.Value).Point;
            var end = after.GetVertex(edge.EndVertex!.Value).Point;
            var floor = new Point3d(4, 3, 0);
            return start == floor && end == to || start == to && end == floor;
        });
        await Assert.That(extended.Curve).IsTypeOf<LineSegment3d>();
        var z = new[] { extended.Curve.Evaluate(extended.Interval.Min).Z, extended.Curve.Evaluate(extended.Interval.Max).Z };
        await SurfaceControlNetEditTests.CheckValues([.. z.Order()], reference["face-control-plane-box-edge"], 1e-12);
        await Assert.That(after.GetFace(face).Plane).IsNull();
        await Assert.That(after.Faces.ToArray().Count(item => item.Plane is not null)).IsEqualTo(5);
        await Assert.That(original.Vertices.ToArray().Any(vertex => vertex.Point == from)).IsTrue();
    }

    [Test]
    public async Task Should_rechart_the_three_original_edges_of_an_edited_planar_triangle()
    {
        var original = EditableControlSheetTests.Polygon(default, new(4, 0, 0), new(0, 3, 0));
        var edited = original.WithFaceControlPointMoves(new(0), [new(new(0, 0), new(0, 0, 1))]);
        var face = edited.Faces[0];
        var loop = edited.GetLoop(face.Loops[0]);
        await Assert.That(loop.TrimCount).IsEqualTo(4);
        await Assert.That(loop.Edges.Length).IsEqualTo(3);
        await Assert.That(edited.GetVertex(loop.GetTrim(3).SingularVertex!.Value).Point).IsEqualTo(new Point3d(0, 0, 1));
        await Assert.That(edited.Edges[1].Curve).IsSameReferenceAs(original.Edges[1].Curve);
    }

    private static async Task CheckBody(Brep body, double[] expected)
    {
        await SurfaceControlNetEditTests.CheckValues(
            [body.Faces.Length, body.Edges.Length, body.Vertices.Length, body.IsManifoldSolid ? 1 : 0], expected[..4], 0);
        await Assert.That(body.GetVolume(1e-6)).IsEqualTo(expected[4]).Within(2e-5);
    }

    private static async Task CheckTopologyIds(Brep before, Brep after)
    {
        for (var i = 0; i < before.Edges.Length; i++)
        {
            await Assert.That(after.Edges[i].StartVertex).IsEqualTo(before.Edges[i].StartVertex);
            await Assert.That(after.Edges[i].EndVertex).IsEqualTo(before.Edges[i].EndVertex);
            await Assert.That(after.GetRadialEdgeUses(new(i)).SequenceEqual(before.GetRadialEdgeUses(new(i)))).IsTrue();
        }
    }

    private static BrepFaceId FaceAtHeight(Brep body, double height)
    {
        for (var i = 0; i < body.Faces.Length; i++)
        {
            var loop = body.GetLoop(body.Faces[i].Loops[0]);
            if (loop.Edges.ToArray().All(use =>
                {
                    var edge = body.GetEdge(use.Edge);
                    return body.GetVertex(edge.StartVertex!.Value).Point.Z == height &&
                        body.GetVertex(edge.EndVertex!.Value).Point.Z == height;
                }))
                return new(i);
        }
        throw new InvalidOperationException("Expected a face at the requested height.");
    }

    private static Brep WithPlanarSupports(Brep body)
    {
        var faces = body.Faces.ToArray().Select(face => new BrepFace(
            SurfaceParameterCurves.TryReadAffinePatch(face.Surface, relativeTolerance: 0)!, face.Surface.ActiveSurfaceBounds,
            face.Loops.ToArray(), face.FirstSideIsReversed)).ToArray();
        return new(body.Vertices.ToArray(), body.Edges.ToArray(), body.Loops.ToArray(), faces,
            body.Shells.ToArray(), body.Regions.ToArray(), body.Tolerance);
    }
}
