namespace TedToolkit.Geometry.Tests;

internal sealed class BrepLoopUvClassificationTests
{
    [Test]
    [Arguments("outer-inside", 0, 2, 1.5, -1)]
    [Arguments("outer-outside", 0, 2, -.1, -1)]
    [Arguments("outer-edge", 0, 2.5, 0, 0)]
    [Arguments("curved-inside", 0, 4.5, 1.5, -1)]
    [Arguments("curved-edge", 0, 4.888888888888889, 1.5, 1)]
    [Arguments("inner-inside", 1, 2, 1.5, -1)]
    [Arguments("inner-outside", 1, .5, 1.5, -1)]
    [Arguments("inner-edge", 1, 1, 1.75, 4)]
    [Arguments("recovered", 0, .5, .5, -1)]
    [Arguments("point", 2, 0, 0, -1)]
    public async Task Should_classify_each_loop_without_applying_the_others(string name, int loop, double u, double v, int edge)
    {
        var body = CreateFace(omitBottomTrim: name == "recovered");
        var reference = (await CurvatureSampleReference.Read())[$"loop-containment-{name}"];
        var result = body.ClassifyLoopUv(new(0), new(loop), new(u, v));
        var expected = (int)reference[0] switch
        {
            1 => BrepLoopUvLocation.Inside,
            2 => BrepLoopUvLocation.Outside,
            3 => BrepLoopUvLocation.Boundary,
            _ => BrepLoopUvLocation.Undetermined,
        };
        await Assert.That(result.Location).IsEqualTo(expected);
        await Assert.That((int)result.Orientation).IsEqualTo((int)reference[1]);
        await Assert.That(result.Edge.HasValue).IsEqualTo(reference[2] != 0);
        if (edge >= 0)
        {
            await Assert.That(result.Edge).IsEqualTo(new BrepEdgeId(edge));
            await Assert.That(result.EdgeParameter!.Value).IsEqualTo(reference[3]).Within(1e-8);
        }
        else
            await Assert.That(result.EdgeParameter).IsNull();
        if (name == "recovered")
            await Assert.That(body.GetLoop(new(0)).GetTrim(0).ParameterCurve).IsNull();
    }

    [Test]
    public async Task Should_report_the_intrinsic_edge_parameter_for_a_uv_tolerance_hit()
    {
        var body = CreateFace();
        var parameter = new Point2d(2.5, -1e-4);
        await Assert.That(body.ClassifyLoopUv(new(0), new(0), parameter).Location).IsEqualTo(BrepLoopUvLocation.Outside);
        var result = body.ClassifyLoopUv(new(0), new(0), parameter, modelTolerance: 1e-3);
        await Assert.That(result.Location).IsEqualTo(BrepLoopUvLocation.Boundary);
        await Assert.That(result.Edge!.Value.Index).IsEqualTo(0);
        await Assert.That(result.EdgeParameter!.Value).IsEqualTo(5.75).Within(1e-9);
    }

    [Test]
    public async Task Should_close_a_uv_gap_and_report_the_nearer_edge_endpoint()
    {
        var body = CreateFace(gapAtFirstVertex: true);
        var result = body.ClassifyLoopUv(new(0), new(0), new(.04, .6));
        await Assert.That(result.Location).IsEqualTo(BrepLoopUvLocation.Boundary);
        await Assert.That(result.Edge!.Value.Index).IsEqualTo(3);
        await Assert.That(result.EdgeParameter!.Value).IsEqualTo(8);
        await Assert.That(body.ClassifyLoopUv(new(0), new(0), new(.06, .2)).Location).IsEqualTo(BrepLoopUvLocation.Outside);
    }

    [Test]
    [Arguments("south", -2)]
    [Arguments("north", 2)]
    public async Task Should_report_a_loop_edge_endpoint_at_any_parameter_on_a_shared_pole(string name, double height)
    {
        var sphere = BrepPrimitives.CreateSphere(Frame3d.Identity, 2);
        BrepFaceId face = new(0);
        var entity = sphere.GetFace(face);
        var surface = entity.NurbsForm;
        var domain = surface.ActiveSurfaceBounds;
        var pole = surface.GetSingularities().Poles.Single(p => Math.Abs(p.Position.Z - height) < 1e-8);
        var row = (await CurvatureSampleReference.Read())[$"loop-pole-{name}"];
        foreach (var fraction in new[] { .37, .83 })
        {
            var uv = pole.Side is SurfaceBoundarySides.MinimumU or SurfaceBoundarySides.MaximumU
                ? new Point2d(pole.Parameters.X, domain.V.Evaluate(fraction))
                : new Point2d(domain.U.Evaluate(fraction), pole.Parameters.Y);
            var result = sphere.ClassifyLoopUv(face, entity.Loops[0], uv);
            await Assert.That((int)row[0]).IsEqualTo(3);
            await Assert.That(result.Location).IsEqualTo(BrepLoopUvLocation.Boundary);
            await Assert.That(result.Edge.HasValue).IsEqualTo(row[1] != 0);
            var edge = sphere.GetEdge(result.Edge!.Value);
            var parameter = result.EdgeParameter!.Value;
            await Assert.That(parameter == edge.Interval.Min || parameter == edge.Interval.Max).IsTrue();
            var vertex = edge.Curve.Evaluate(parameter);
            await Assert.That(vertex.OffsetFrom(new(row[2], row[3], row[4])).Length).IsLessThan(1e-8);
        }
    }

    private static Brep CreateFace(bool omitBottomTrim = false, bool gapAtFirstVertex = false)
    {
        Point3d[] corners = [new(0, 0, 0), new(4, 0, 0), new(4, 3, 0), new(0, 3, 0),
            new(1, 1, 0), new(1, 2, 0), new(3, 2, 0), new(3, 1, 0)];
        var edges = new BrepEdge[8];
        var trims = new BrepEdgeUse[8];
        for (var i = 0; i < edges.Length; i++)
        {
            var end = i / 4 * 4 + (i + 1) % 4;
            var a = corners[i];
            var b = corners[end];
            BSplineCurve spatial = i == 1 ? new(2, [a, new(6, 1.5, 0), b], [2, 2, 2, 8, 8, 8], [1, .8, 1]) :
                new(1, [a, b], [2, 2, 8, 8]);
            edges[i] = new(spatial, new(2, 8), new(i), new(end)) { Tolerance = 1e-6 };
            ICurve3d uv = spatial;
            if (gapAtFirstVertex && i == 0)
                uv = new LineSegment3d(new(.2, 0, 0), b);
            if (gapAtFirstVertex && i == 3)
                uv = new LineSegment3d(a, new(0, .75, 0));
            if (omitBottomTrim && i == 0)
                uv = null!;
            trims[i] = new(new(i), false, uv);
        }
        var plane = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        return new(corners.Select(p => new BrepVertex(p)).ToArray(), edges,
            [new(trims[..4]), new(trims[4..]), new(Array.Empty<BrepTrim>(), new(0))],
            [new(plane, new(-2, -2, 7, 5), [new(0), new(1), new(2)])], [], []);
    }
}
