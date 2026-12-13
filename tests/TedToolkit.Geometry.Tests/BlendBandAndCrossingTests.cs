namespace TedToolkit.Geometry.Tests;

internal sealed class BlendBandAndCrossingTests
{
    [Test]
    public async Task Should_judge_the_seam_at_the_rail_foot_even_for_a_distant_point_or_a_bounded_endpoint()
    {
        double[] knots = [0, 0, 1, 1];
        var flat = BrepPrimitives.CreateSurfaceSheet(new BSplineSurface(1, 1,
            [new(0,-1,0), new(0,0,0), new(1,-1,0), new(1,0,0)], knots, knots));
        var twist = BrepPrimitives.CreateSurfaceSheet(new BSplineSurface(1, 1,
            [new(0,0,0), new(0,1,-.8), new(1,0,0), new(1,1,.2)], knots, knots));
        var body = BrepStitcher.IntoShell([flat, twist], 1e-8).Body;
        var seam = Enumerable.Range(0, body.Edges.Length).Select(i => new BrepEdgeId(i))
            .Single(id => body.GetRadialEdgeUses(id).Length == 2);
        var edge = body.GetEdge(seam);
        foreach (var (x, z, foot, tangent) in new[] { (.8,0d,.8,true), (.8,100d,.8,true), (.34,0d,.34,false), (3d,0d,1d,false) })
        {
            await Assert.That(body.TryGetRolloverCrossingTangency(seam, new(x, 0, z), .02, out var judgement, out var failure)).IsTrue();
            await Assert.That(failure).IsNull();
            await Assert.That(edge.Curve.Evaluate(judgement.Parameter).X).IsEqualTo(foot).Within(1e-8);
            await Assert.That(judgement.IsTangent).IsEqualTo(tangent);
            await Assert.That(judgement.OppositeNormals).IsFalse();
        }
        var other = body.GetRadialEdgeUses(seam)[1].Face;
        var reversed = BrepStitcher.FlipFaces(body, [other]);
        await Assert.That(reversed.TryGetRolloverCrossingTangency(seam, new(.8, 0, 0), .02, out var flipped, out _)).IsTrue();
        await Assert.That(flipped.IsTangent && flipped.OppositeNormals).IsTrue();

        var free = BrepPrimitives.CreateSurfaceSheet(flat.Faces[0].Surface);
        await Assert.That(free.TryGetRolloverCrossingTangency(new(0), default, .02, out _, out var notManifold)).IsFalse();
        await Assert.That(notManifold).IsNull();
        var missing = new Brep([], [default], [], [], [], []);
        await Assert.That(missing.TryGetRolloverCrossingTangency(new(0), default, .02, out _, out var noCurve)).IsFalse();
        await Assert.That(noCurve!.Value).IsEqualTo(BrepRolloverCrossingInput.SideEdgeCurve);
    }

    [Test]
    public async Task Should_drop_on_the_opposite_curved_extrusion_and_follow_its_signed_offset()
    {
        var outline = new PlanarProfileLoop([new ProfileBezier([new(0,0), new(1,-1), new(2,0)]),
            new ProfileLine(new(2,0),new(2,2)), new ProfileLine(new(2,2),new(0,2)), new ProfileLine(new(0,2),new(0,0))]);
        var body = BrepPrimitives.CreateProfilePrism(new(outline), Frame3d.Identity, 0, 2);
        var guide = Enumerable.Range(0, body.Edges.Length).Select(i => new BrepEdgeId(i)).Single(id =>
            body.GetEdge(id).Curve.Evaluate(body.GetEdge(id).Interval.Midpoint) == new Point3d(1,-.5,2));
        var cap = body.GetRadialEdgeUses(guide).ToArray().Select(use => use.Face).Single(id =>
            body.GetFace(id).Surface.ControlPoints.ToArray().All(p => p.Z == 2));
        foreach (var sign in new[] { -1d, 1d })
        foreach (var u in new[] { .25, .75 })
        {
            var expected = new Vector3d(4*u-2, -2, 0);
            var unit = expected.Scale(sign/expected.Length);
            var station = new Point3d(2*u, 2*u*(u-1), 1).Along(expected, .15/expected.Length);
            await Assert.That(body.TryGetPlanarChamferBandInward(guide, cap, station, 3*sign, out var inward, out var failure)).IsTrue();
            await Assert.That(failure).IsNull();
            await Assert.That(inward.Subtract(unit).Length).IsLessThan(1e-7);
        }
    }

    [Test]
    public async Task Should_distinguish_a_free_boundary_from_a_missing_occurrence_and_a_coplanar_neighbor()
    {
        var sheet = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 3, 2);
        await Assert.That(sheet.TryGetPlanarChamferBandInward(new(0), new(0), default, 1, out _, out var missing)).IsFalse();
        await Assert.That(missing!.Value).IsEqualTo(BrepChamferBandInput.OtherSupport);
        var edges = sheet.Edges.ToArray().Append(new BrepEdge(new Line3d(default,new(1,0,0)), new(0,1), null, null)).ToArray();
        var wire = new Brep(sheet.Vertices.ToArray(), edges, sheet.Loops.ToArray(), sheet.Faces.ToArray(),
            sheet.Shells.ToArray(), sheet.Regions.ToArray());
        await Assert.That(wire.TryGetPlanarChamferBandInward(new(edges.Length-1), new(0), default, 1, out _, out missing)).IsFalse();
        await Assert.That(missing!.Value).IsEqualTo(BrepChamferBandInput.EdgeUse);
        var cut = new PlanarSurface3d(new(1,0,0), new(0,1,0), new(0,0,1));
        var split = sheet.SplitFaces([new(0)], [(cut, new Bounds2d(-1,-1,3,1))])!.Value.Body;
        var seam = Enumerable.Range(0,split.Edges.Length).Select(i => new BrepEdgeId(i)).Single(e => split.GetRadialEdgeUses(e).Length==2);
        await Assert.That(split.TryGetPlanarChamferBandInward(seam, new(0), default, 1, out _, out missing)).IsFalse();
        await Assert.That(missing).IsNull();
    }
}
