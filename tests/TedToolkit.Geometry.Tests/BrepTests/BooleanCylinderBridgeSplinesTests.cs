namespace TedToolkit.Geometry.Tests.BrepTests;

internal sealed class BooleanCylinderBridgeSplinesTests
{
    /// <summary>Preserves the bridge's endpoints, parameters, and two trim uses while completing the face overlap check.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_compose_a_cylindrical_bridge_without_moving_its_terminals(bool swapped)
    {
        BrepFaceId face = new(0);
        BrepEdgeId bridge = new(0);
        var source = CreateBridge(swapped, leavesChart: false);
        var original = source.GetEdge(bridge);
        var trace = (CurveOnSurface)original.Curve;
        await Assert.That(source.CheckFaceBoundaryCoincidence(face).HasUnmeasuredEdges).IsTrue();

        var result = source.ComposeBooleanCylinderBridges(CancellationToken.None);

        var edge = result.GetEdge(bridge);
        await Assert.That(edge.Curve is BSplineCurve).IsTrue();
        await Assert.That(edge.Interval).IsEqualTo(original.Interval);
        await Assert.That(edge.Curve.DomainStart).IsEqualTo(trace.DomainStart);
        await Assert.That(edge.Curve.DomainEnd).IsEqualTo(trace.DomainEnd);
        await Assert.That(edge.Curve.Evaluate(edge.Interval.Min)).IsEqualTo(trace.Evaluate(edge.Interval.Min));
        await Assert.That(edge.Curve.Evaluate(edge.Interval.Max, SplineKnotSide.Left))
            .IsEqualTo(trace.Evaluate(edge.Interval.Max, SplineKnotSide.Left));
        await Assert.That(edge.Tolerance).IsEqualTo(original.Tolerance);
        await Assert.That((edge.StartVertex, edge.EndVertex)).IsEqualTo((original.StartVertex, original.EndVertex));
        await Assert.That(result.Vertices.SequenceEqual(source.Vertices)).IsTrue();
        await Assert.That(ReferenceEquals(result.GetFace(face), source.GetFace(face))).IsTrue();
        await Assert.That(result.GetRadialEdgeUses(bridge).SequenceEqual(source.GetRadialEdgeUses(bridge))).IsTrue();
        await Assert.That(result.GetLoop(new(0)).Edges.SequenceEqual(source.GetLoop(new(0)).Edges)).IsTrue();
        await Assert.That(ReferenceEquals(source.GetEdge(bridge).Curve, trace)).IsTrue();
        var budget = original.Tolerance / 64;
        await Assert.That(edge.Curve.TryBoundLiftGap(trace.ParameterCurve, trace.Surface, out var gap, edge.Interval,
            resolution: budget / 16, sufficientBound: budget)).IsTrue();
        await Assert.That(gap).IsLessThanOrEqualTo(budget);
        var boundary = result.CheckFaceBoundaryCoincidence(face);
        await Assert.That(boundary.HasUnmeasuredEdges).IsFalse();
        await Assert.That(boundary.OverlappingEdges.HasValue).IsFalse();
    }

    /// <summary>Retains a bridge whose authored UV control hull leaves the single supported chart.</summary>
    [Test]
    public async Task Should_keep_the_original_lift_when_its_uv_net_leaves_the_chart()
    {
        var source = CreateBridge(swapped: false, leavesChart: true);

        var result = source.ComposeBooleanCylinderBridges(CancellationToken.None);

        await Assert.That(ReferenceEquals(result, source)).IsTrue();
        await Assert.That(result.CheckFaceBoundaryCoincidence(new(0)).HasUnmeasuredEdges).IsTrue();
    }

    private static Brep CreateBridge(bool swapped, bool leavesChart)
    {
        const double radius = 5;
        var middleWeight = Math.Sqrt(.5);
        var surface = new BSplineSurface(2, 1,
            [new(radius, 0, 0), new(radius, 0, 4), new(radius, radius, 0), new(radius, radius, 4), new(0, radius, 0), new(0, radius, 4)],
            [0, 0, 0, 1, 1, 1], [0, 0, 1, 1], [1, 1, middleWeight, middleWeight, 1, 1]);
        if (swapped)
            surface = surface.SwapUV();

        Point2d[] positions = [Chart(0, 0), Chart(1, 0), Chart(1, 1), Chart(0, 1), Chart(.65, .7)];
        var vertices = positions.Select(point => new BrepVertex(surface.Evaluate(point.X, point.Y))).ToArray();
        var parameters = new BSplineCurve(3, [Point(positions[0]), Point(Chart(leavesChart ? -.1 : .18, .2)),
            Point(Chart(.46, .5)), Point(positions[4])], [0, 0, 0, 0, 1, 1, 1, 1], [1, .9, .8, 1]);
        var bridge = new CurveOnSurface(surface, parameters);
        var edges = new BrepEdge[5];
        edges[0] = new(bridge, new(0, 1), new(0), new(4)) { Tolerance = Brep.DefaultTolerance };
        var trims = new BrepTrim[6];
        trims[0] = new(new(0), null, false, parameters);
        trims[1] = new(new(0), null, true, parameters);
        for (var i = 0; i < 4; i++)
        {
            var next = (i + 1) % 4;
            var uv = new BSplineCurve(1, [Point(positions[i]), Point(positions[next])], [0, 0, 1, 1]);
            var side = new CurveOnSurface(surface, uv);
            if (!side.TryExtractExactIsoparametricCurve(new(0, 1), out var line))
                throw new InvalidOperationException("The synthetic cylinder side must be an exact isoparametric curve.");
            edges[i + 1] = new(line, new(0, 1), new(i), new(next));
            trims[i + 2] = new(new(i + 1), null, false, uv);
        }

        var face = new BrepFace(surface, [new(0)], firstSideIsReversed: false, surfaceLabel: new CylinderFaceLabel(Frame3d.Identity, radius));
        return new(vertices, edges, [new(trims)], [face], [], []);

        Point2d Chart(double u, double v) => swapped ? new(v, u) : new(u, v);
        static Point3d Point(Point2d uv) => new(uv.X, uv.Y, 0);
    }
}
