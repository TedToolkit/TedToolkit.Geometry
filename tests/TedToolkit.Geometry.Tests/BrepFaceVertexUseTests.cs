namespace TedToolkit.Geometry.Tests;

internal sealed class BrepFaceVertexUseTests
{
    [Test]
    [Arguments(0)]
    [Arguments(1)]
    [Arguments(2)]
    [Arguments(3)]
    [Arguments(4)]
    public async Task Should_match_native_projection_and_face_vertex_validation(int scenario)
    {
        var native = (await CurvatureSampleReference.Read())["brep-face-vertex-uses"];
        var body = MakeFace(scenario);
        var loop = scenario >= 3 ? new BrepLoopId(1) : new(0);
        var offset = scenario * 6;
        var found = body.TryEvaluateFaceVertexUseUv(new(new(0), scenario == 2), loop, 0, out var sample);
        await Assert.That(found).IsEqualTo(native[offset + 3] != 0);
        if (found)
        {
            await Assert.That(sample.Vertex.Index).IsEqualTo(scenario >= 3 ? 4 : 0);
            await Assert.That(sample.Parameters.X).IsEqualTo(native[offset + 4]).Within(1e-7);
            await Assert.That(sample.Parameters.Y).IsEqualTo(native[offset + 5]).Within(1e-7);
            if (scenario == 2)
                await Assert.That(sample.Distance).IsEqualTo(.01).Within(1e-10);
        }
        if (native[offset] != 0)
        {
            var validation = body.CheckFaceVertices(new(0));
            await Assert.That(validation.Any(issue => !issue.IsMissingOccurrence)).IsEqualTo(native[offset + 1] != 0);
            await Assert.That(validation.Any(issue => issue.IsMissingOccurrence)).IsEqualTo(native[offset + 2] != 0);
        }
        if (scenario == 1)
            await Assert.That(body.GetLoop(loop).GetTrim(0).ParameterCurve).IsNull();
    }

    [Test]
    public async Task Should_keep_the_native_parameter_representatives_of_spherical_seam_vertices()
    {
        var native = (await CurvatureSampleReference.Read())["brep-face-vertex-use-sphere"];
        var body = BrepPrimitives.CreateSphere(Frame3d.Identity, 2);
        var face = body.GetFace(new(0));
        var side = new BrepFaceUse(new(0), face.FirstSideIsReversed);
        var loopId = face.Loops[0];
        var loop = body.GetLoop(loopId);
        var domain = face.Surface.ActiveSurfaceBounds;
        var actual = new List<(double Z, double U, double V)>();
        for (var i = 0; i < loop.TrimCount; i++)
        {
            if (body.GetLoopTrim(side, loopId, i).Edge is null)
                continue;
            await Assert.That(body.TryEvaluateFaceVertexUseUv(side, loopId, i, out var sample)).IsTrue();
            actual.Add((body.GetVertex(sample.Vertex).Point.Z, (sample.Parameters.X - domain.Min.X) / domain.Width,
                (sample.Parameters.Y - domain.Min.Y) / domain.Height));
            await Assert.That(sample.Distance).IsLessThan(1e-8);
        }
        var ordered = actual.OrderBy(row => row.Z).ThenBy(row => row.U).ToArray();
        await Assert.That(ordered.Length).IsEqualTo(native.Length / 3);
        for (var i = 0; i < ordered.Length; i++)
        {
            await Assert.That(ordered[i].Z).IsEqualTo(native[3 * i]).Within(1e-8);
            await Assert.That(ordered[i].U).IsEqualTo(native[3 * i + 1]).Within(1e-8);
            await Assert.That(ordered[i].V).IsEqualTo(native[3 * i + 2]).Within(1e-8);
        }
        await Assert.That(body.CheckFaceVertices(new(0))).IsEmpty();
    }

    [Test]
    public async Task Should_find_an_end_vertex_missing_a_start_occurrence()
    {
        var body = MakeFace(0);
        var original = body.GetLoop(new(0)).Edges[0];
        var broken = new Brep(body.Vertices.ToArray(), body.Edges.ToArray(), [new(new[] { original })], body.Faces.ToArray(),
            body.Shells.ToArray(), body.Regions.ToArray(), body.Tolerance);
        var issue = broken.CheckFaceVertices(new(0)).Single();
        await Assert.That(issue.IsMissingOccurrence).IsTrue();
        await Assert.That(issue.Vertex).IsEqualTo(new BrepVertexId(1));
    }

    [Test]
    public async Task Should_report_a_vertex_projecting_outside_the_trim_before_measuring_solid_gaps()
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 2, 3, 4);
        var faces = box.Faces.ToArray();
        var first = faces[0];
        var plane = first.Plane ?? SurfaceParameterCurves.TryReadAffinePatch(first.NurbsForm)!;
        var chart = first.Surface.ActiveSurfaceBounds;
        var loop = first.Loops[0];
        var trim = box.GetLoopTrim(new(new(0), first.FirstSideIsReversed), loop, 0);
        var edge = box.GetEdge(trim.Edge!.Value);
        var vertex = (trim.IsReversed ? edge.EndVertex : edge.StartVertex)!.Value;
        var outside = new Point2d(chart.Max.X + chart.Width, chart.Midpoint.Y);
        var position = plane.Evaluate(outside.X, outside.Y).Along(plane.Normal, .1);
        var vertices = box.Vertices.ToArray();
        vertices[vertex.Index] = vertices[vertex.Index] with { Point = position };
        var expanded = new Bounds2d(chart.Min.X, chart.Min.Y, outside.X + chart.Width, chart.Max.Y);
        faces[0] = new(plane, expanded, first.Loops.ToArray(), first.FirstSideIsReversed);
        var changed = new Brep(vertices, box.Edges.ToArray(), box.Loops.ToArray(), faces, box.Shells.ToArray(),
            box.Regions.ToArray(), box.Tolerance);

        var result = changed.CheckOutwardSolid();
        await Assert.That(result.Status).IsEqualTo(BrepSolidCheckStatus.InvalidFaceVertices);
        var witness = result.FaceVertexIssue!.Value;
        await Assert.That(witness.Face).IsEqualTo(new BrepFaceId(0));
        await Assert.That(witness.Issue.Vertex).IsEqualTo(vertex);
        await Assert.That(witness.Issue.Parameters!.Value.X).IsEqualTo(outside.X).Within(1e-10);
        await Assert.That(result.Gaps).IsNull();
    }

    [Test]
    public async Task Should_cancel_the_vertex_use_checks()
    {
        var body = MakeFace(0);
        using var source = new CancellationTokenSource();
        source.Cancel();
        await Assert.That(() => body.CheckFaceVertices(new(0), source.Token)).Throws<OperationCanceledException>();
        await Assert.That(() => body.TryEvaluateFaceVertexUseUv(new(new(0), false), new(0), 0, out _, source.Token))
            .Throws<OperationCanceledException>();
    }

    internal static Brep MakeFace(int scenario)
    {
        Point3d[] corners = [default, new(10, 0, 0), new(10, 10, 0), new(0, 10, 0)];
        var vertices = corners.Select(point => new BrepVertex(point) { Tolerance = 1e-7 }).ToList();
        if (scenario == 2)
            vertices[0] = vertices[0] with { Point = new(.25, .125, .01) };
        var spatial = new List<BrepEdge>();
        var uses = new List<BrepEdgeUse>();
        for (var i = 0; i < corners.Length; i++)
        {
            var j = (i + 1) % corners.Length;
            var curve = new LineSegment3d(corners[i], corners[j]);
            spatial.Add(new(curve, new(0, 1), new(i), new(j)) { Tolerance = 1e-7 });
            uses.Add(new(new(i), false, i == 0 && scenario == 1 ? null! : curve));
        }
        var loops = new List<BrepLoop> { new([.. uses]) };
        if (scenario >= 3)
        {
            loops.Add(new([], new(vertices.Count)));
            vertices.Add(new(scenario == 3 ? new(3, 2, .01) : new(11, 4, .1)) { Tolerance = 1e-7 });
        }
        var plane = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        var ids = Enumerable.Range(0, loops.Count).Select(i => new BrepLoopId(i)).ToArray();
        return new([.. vertices], [.. spatial], [.. loops], [new(plane, new(-2, -2, 12, 12), ids)],
            [new(new(0), [new(new(0), false), new(new(0), true)])], [new(true, [new(0)])], 1e-7);
    }
}
