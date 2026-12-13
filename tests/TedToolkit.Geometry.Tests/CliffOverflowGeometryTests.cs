namespace TedToolkit.Geometry.Tests;

internal sealed class CliffOverflowGeometryTests
{
    [Test]
    public async Task Should_read_both_face_orientations_of_the_stock_and_reject_a_curved_cliff()
    {
        var body = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 20, 30);
        var center = new Point3d(5, 10, 15);
        for (var i = 0; i < body.Faces.Length; ++i)
        {
            await Assert.That(body.TryGetOutwardCliffPlane(new(i), out var plane, out var missing)).IsTrue();
            await Assert.That(missing).IsNull();
            await Assert.That(plane.Normal.Dot(center.OffsetFrom(plane.Origin))).IsLessThan(-4.9);
            await Assert.That(plane.Normal.Length).IsEqualTo(1d).Within(1e-12);
        }
        var cylinder = BrepPrimitives.CreateCylinder(Frame3d.Identity, 2, 3);
        var side = Enumerable.Range(0, cylinder.Faces.Length).Select(i => new BrepFaceId(i))
            .Single(i => cylinder.GetFace(i).SurfaceLabel is CylinderFaceLabel);
        await Assert.That(cylinder.TryGetOutwardCliffPlane(side, out _, out var curved)).IsFalse();
        await Assert.That(curved!.Value).IsEqualTo(new CliffPlaneFailure(side, CliffPlaneInput.Plane));
        var carrier = new Brep([], [], [], [body.GetFace(new(0)).WithLoops([])], [], []);
        await Assert.That(carrier.TryGetOutwardCliffPlane(new(0), out _, out var absent)).IsFalse();
        await Assert.That(absent!.Value).IsEqualTo(new CliffPlaneFailure(new(0), CliffPlaneInput.OutwardFaceUse));
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_keep_the_closed_edge_intervals_in_native_path_order(bool reverse)
    {
        var disk = BrepPrimitives.CreatePlanarCircle(Frame3d.Identity, 2);
        var edge = disk.GetEdge(new(0));
        var lo = edge.Interval.Evaluate(.25);
        var hi = edge.Interval.Evaluate(.75);
        var p = edge.Curve.Evaluate(reverse ? hi : lo);
        var q = edge.Curve.Evaluate(reverse ? lo : hi);
        await Assert.That(disk.TryGetCliffOverflowEdgePaths(new(0), p, q, out var paths, out var failure)).IsTrue();
        await Assert.That(failure).IsNull();
        await Assert.That(paths.Length).IsEqualTo(2);
        await Assert.That(paths[0].Length).IsEqualTo(1);
        await Assert.That(paths[1].Length).IsEqualTo(2);
        await Match(paths[0][0], lo, hi);
        await Match(paths[1][reverse ? 1 : 0], edge.Interval.Min, lo);
        await Match(paths[1][reverse ? 0 : 1], hi, edge.Interval.Max);
        async Task Match(SurfaceBoundaryEdge piece, double a, double b)
        {
            await Assert.That(ReferenceEquals(piece.Curve, edge.Curve)).IsTrue();
            await Assert.That(piece.Interval.Min).IsEqualTo(a).Within(1e-10);
            await Assert.That(piece.Interval.Max).IsEqualTo(b).Within(1e-10);
        }
    }

    [Test]
    public async Task Should_drop_on_the_modeled_edge_interval_and_distinguish_absent_vertices_from_a_bad_foot()
    {
        var curve = new Line3d(default, new(1, 0, 0));
        var edge = new BrepEdge(curve, new(2, 6), new(0), new(1));
        Brep Carrier(BrepEdge e) => new([new(new(2, 0, 0)), new(new(6, 0, 0))], [e], [], [], [], []);
        var body = Carrier(edge);
        await Assert.That(body.TryGetCliffOverflowEdgePaths(new(0), new(3, 1, 0), new(5, 0, 0),
            out var paths, out var firstFailure, .1)).IsTrue();
        await Assert.That(firstFailure).IsNull();
        await Assert.That(paths.Single().Single().Interval).IsEqualTo(new ParameterInterval(3, 5));
        await Assert.That(body.TryGetCliffOverflowEdgePaths(new(0), new(0, 0, 0), new(3, 0, 0),
            out paths, out var outside, .1)).IsFalse();
        await Assert.That(paths.IsEmpty).IsTrue();
        await Assert.That(outside!.Value).IsEqualTo(CliffEdgePathFailure.EdgePieceEndOntoEdge);
        await Assert.That(body.TryGetCliffOverflowEdgePaths(new(0), new(3, 0, 0), new(3, 0, 0),
            out paths, out _)).IsTrue();
        await Assert.That(paths.Single().IsEmpty).IsTrue();
        foreach (var start in new[] { true, false })
        {
            var incomplete = Carrier(start ? edge with { StartVertex = null } : edge with { EndVertex = null });
            await Assert.That(incomplete.TryGetCliffOverflowEdgePaths(new(0), new(3, 0, 0), new(5, 0, 0),
                out paths, out var missing)).IsFalse();
            await Assert.That(paths.IsEmpty).IsTrue();
            await Assert.That(missing!.Value).IsEqualTo(start ? CliffEdgePathFailure.EdgeStartVertex : CliffEdgePathFailure.EdgeEndVertex);
            await Assert.That(incomplete.TryGetCliffOverflowEdgePaths(new(0), new(3, 10.5, 0), new(5, 0, 0),
                out _, out var priority, 1)).IsFalse();
            await Assert.That(priority!.Value).IsEqualTo(CliffEdgePathFailure.EdgePieceEndOntoEdge);
        }
    }
}
