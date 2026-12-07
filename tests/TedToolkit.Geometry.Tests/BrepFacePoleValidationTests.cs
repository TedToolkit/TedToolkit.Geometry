namespace TedToolkit.Geometry.Tests;

internal sealed class BrepFacePoleValidationTests
{
    [Test]
    [Arguments(0)]
    [Arguments(1)]
    [Arguments(2)]
    [Arguments(3)]
    [Arguments(4)]
    [Arguments(5)]
    [Arguments(6)]
    public async Task Should_match_the_native_pole_classification_and_vertex_requirement(int scenario)
    {
        var native = (await CurvatureSampleReference.Read())["brep-face-pole-validation"];
        var body = scenario == 6 ? BrepPrimitives.CreateSphere(Frame3d.Identity, 2) : MakeFace(scenario);
        var offset = 0;
        for (var i = 0; i < scenario; i++)
            offset += 3 + (int)native[offset + 2];

        var checks = body.CheckFacePoles(new(0));
        var form = body.GetFace(new(0)).NurbsForm;
        var approximate = form.GetSingularities(body.Tolerance / 2).ApproximateSides;
        await Assert.That(checks.Any(check => check.RequiresVertex)).IsEqualTo(native[offset] != 0);
        await Assert.That(approximate != SurfaceBoundarySides.None).IsEqualTo(native[offset + 1] != 0);
        await Assert.That(checks.Length).IsEqualTo((int)native[offset + 2]);
        for (var i = 0; i < checks.Length; i++)
        {
            var expected = native[offset + 3 + i] switch
            {
                1 => BrepFacePointLocation.Vertex,
                2 => BrepFacePointLocation.Edge,
                3 => BrepFacePointLocation.Interior,
                _ => BrepFacePointLocation.Outside,
            };
            var check = checks[i];
            await Assert.That(check.Location).IsEqualTo(expected);
            if (check.Vertex is { } vertex)
                await Assert.That(body.GetVertex(vertex).Point.OffsetFrom(check.Pole.Position).Length).IsLessThanOrEqualTo(body.Tolerance);
            if (check.FaceParameters is { } uv)
            {
                var point = body.GetFace(new(0)).Surface.Evaluate(uv.X, uv.Y);
                await Assert.That(point.OffsetFrom(check.Pole.Position).Length).IsLessThanOrEqualTo(body.Tolerance);
                await Assert.That(uv.X).IsEqualTo(.5).Within(1e-7);
                await Assert.That(uv.Y).IsEqualTo(.5).Within(1e-7);
                await Assert.That(check.Pole.Parameters.X).IsEqualTo(0);
            }
        }
        if (scenario == 3)
            await Assert.That(checks.Single().Edge).IsEqualTo(new BrepEdgeId(3));
    }

    [Test]
    public async Task Should_report_a_pole_inside_a_face_before_checking_solid_gaps()
    {
        var body = BrepPrimitives.CreateBox(Frame3d.Identity, 2, 3, 4);
        var faces = body.Faces.ToArray();
        var original = faces[0];
        var support = MakeFace(2, new(10, 10, 10)).GetFace(new(0));
        var loops = body.Loops.ToArray();
        var loop = original.Loops[0];
        var uses = loops[loop.Index].Edges.ToArray();
        var fixtureUses = MakeFace(2).Loops[0].Edges;
        for (var i = 0; i < uses.Length; i++)
            uses[i] = uses[i] with { ParameterCurve = fixtureUses[i].ParameterCurve };
        loops[loop.Index] = new(uses);
        faces[0] = new(support.NurbsForm, [loop], original.FirstSideIsReversed, modeledDomain: support.ModeledDomain);
        var changed = new Brep(body.Vertices.ToArray(), body.Edges.ToArray(), loops, faces, body.Shells.ToArray(),
            body.Regions.ToArray(), body.Tolerance);
        var result = changed.CheckOutwardSolid();
        await Assert.That(result.Status).IsEqualTo(BrepSolidCheckStatus.InvalidFaceSurface);
        await Assert.That(result.FaceSurfaceIssue).IsEqualTo((new BrepFaceId(0), BrepFaceSurfaceIssues.UnmarkedPole));
        await Assert.That(result.FacePoleIssue?.Location).IsEqualTo(BrepFacePointLocation.Interior);
        await Assert.That(result.Gaps).IsNull();
        await Assert.That(result.Volume).IsNull();
    }

    [Test]
    public async Task Should_cancel_the_pole_scan()
    {
        var body = MakeFace(0);
        using var cancellation = new CancellationTokenSource();
        cancellation.Cancel();
        await Assert.That(() => body.CheckFacePoles(new(0), cancellation.Token)).Throws<OperationCanceledException>();
    }

    internal static Brep MakeFace(int scenario, Vector3d translation = default)
    {
        var domain = scenario switch
        {
            0 => new Bounds2d(0, .2, .8, .8),
            1 => new(.65, .2, .9, .8),
            2 or 5 => new(.4, .2, .8, .8),
            3 => new(.5, .2, .8, .8),
            _ => new(.1, .2, .9, .8),
        };
        const double epsilon = 4e-9;
        const double middle = .25 * (1 + epsilon);
        Point3d[] controls = scenario == 4
            ? [new(0, -epsilon / 2, 0), new(0, epsilon / 2, 0), new(.5, -middle, 0), new(.5, middle, 0), new(1, -.5, 0), new(1, .5, 0)]
            : [default, default, new(-.5, -.25, 0), new(-.5, .25, 0), new(1, -.5, 0), new(1, .5, 0)];
        var net = new BSplineSurface(2, 1, Array.ConvertAll(controls, point => point.Along(translation, 1)),
            [0, 0, 0, 1, 1, 1], [0, 0, 1, 1]);
        var min = domain.Min;
        var max = domain.Max;
        Point2d[] outer = scenario == 0 ? [new(0, .5), new(.8, .2), new(.8, .8)] :
            [min, new(max.X, min.Y), max, new(min.X, max.Y)];
        Point2d[][] rings = scenario == 5 ? [outer, [new(.47, .4), new(.47, .6), new(.54, .6), new(.54, .4)]] : [outer];
        var vertices = new List<BrepVertex>();
        var edges = new List<BrepEdge>();
        var loops = new List<BrepLoop>();
        foreach (var ring in rings)
        {
            var first = vertices.Count;
            vertices.AddRange(ring.Select(uv => new BrepVertex(Lift(uv)) { Tolerance = 1e-7 }));
            var uses = new BrepEdgeUse[ring.Length];
            for (var i = 0; i < ring.Length; i++)
            {
                var j = (i + 1) % ring.Length;
                var a = ring[i];
                var b = ring[j];
                var start = vertices[first + i].Point;
                var end = vertices[first + j].Point;
                var midpoint = Lift(new((a.X + b.X) / 2, (a.Y + b.Y) / 2));
                var chordMidpoint = start.Along(end.OffsetFrom(start), .5);
                var control = midpoint.Along(midpoint.OffsetFrom(chordMidpoint), 1);
                var curve = new BSplineCurve(2, [start, control, end], [0, 0, 0, 1, 1, 1]);
                var trim = new LineSegment3d(new(a.X, a.Y, 0), new(b.X, b.Y, 0));
                uses[i] = new(new(edges.Count), false, trim);
                edges.Add(new(curve, new(0, 1), new(first + i), new(first + j)) { Tolerance = 1e-7 });
            }
            loops.Add(new(uses));
        }
        var ids = Enumerable.Range(0, loops.Count).Select(index => new BrepLoopId(index)).ToArray();
        return new([.. vertices], [.. edges], [.. loops], [new(net, ids, false, modeledDomain: domain)],
            [new(new(0), [new(new(0), false), new(new(0), true)])], [new(true, [new(0)])], 1e-7);

        Point3d Lift(Point2d uv)
        {
            var (u, v) = (uv.X, uv.Y);
            var point = scenario == 4 ? new Point3d(u, (epsilon + (1 - epsilon) * u) * (v - .5), 0) :
                new Point3d(u * (2 * u - 1), u * (v - .5), 0);
            return point.Along(translation, 1);
        }
    }
}
