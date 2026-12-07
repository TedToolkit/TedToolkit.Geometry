namespace TedToolkit.Geometry.Tests;

internal sealed class BrepClearanceTests
{
    [Test]
    [Arguments(0, false, .04, .02, 1e-7, BrepClearanceStatus.Clear)]
    [Arguments(1, false, .04, .08, 1e-7, BrepClearanceStatus.Contact)]
    [Arguments(2, true, .04, .02, 1e-7, BrepClearanceStatus.Clear)]
    [Arguments(3, true, .04, .08, 1e-7, BrepClearanceStatus.Contact)]
    [Arguments(4, false, .05, .04, .03, BrepClearanceStatus.Inconclusive)]
    [Arguments(5, false, 0, .08, 1e-7, BrepClearanceStatus.Clear)]
    public async Task Should_check_a_vertex_ball_against_unrelated_topology(int observation, bool withFace,
        double gap, double radius, double zone, BrepClearanceStatus expected)
    {
        var native = (await CurvatureSampleReference.Read())["brep-vertex-clearance"];
        var sheet = withFace ? MakeSheet() : null;
        var vertices = sheet?.Vertices.ToArray().ToList() ?? [];
        var edges = sheet?.Edges.ToArray().ToList() ?? [];
        if (!withFace)
        {
            var start = AddVertex(vertices, default, 1e-7);
            var end = AddVertex(vertices, new(1, 0, 0), 1e-7);
            AddEdge(vertices, edges, start, end, zone);
        }
        var vertex = AddVertex(vertices, new(.5, gap, withFace ? .5 : 0), radius);
        var result = MakeBody(vertices, edges, sheet).GetVertexClearance(vertex);
        await CheckResult(result, expected, native[observation], withFace, radius);
    }

    [Test]
    [Arguments(0, false, false, .05, .02, 1e-7, BrepClearanceStatus.Clear)]
    [Arguments(1, false, false, .05, .08, 1e-7, BrepClearanceStatus.Contact)]
    [Arguments(2, true, false, .05, .02, 1e-7, BrepClearanceStatus.Clear)]
    [Arguments(3, true, false, .05, .08, 1e-7, BrepClearanceStatus.Contact)]
    [Arguments(4, false, false, .05, .04, .03, BrepClearanceStatus.Inconclusive)]
    [Arguments(5, false, true, 0, .08, 1e-7, BrepClearanceStatus.Clear)]
    public async Task Should_check_an_edge_tube_and_exempt_shared_topology(int observation, bool withFace, bool shared,
        double gap, double radius, double zone, BrepClearanceStatus expected)
    {
        var native = (await CurvatureSampleReference.Read())["brep-edge-clearance"];
        var sheet = withFace ? MakeSheet() : null;
        var vertices = sheet?.Vertices.ToArray().ToList() ?? [];
        var edges = sheet?.Edges.ToArray().ToList() ?? [];
        var z = withFace ? .5 : 0;
        var start = AddVertex(vertices, new(.2, gap, z), 1e-7);
        var end = AddVertex(vertices, new(.8, gap, z), 1e-7);
        var edge = AddEdge(vertices, edges, start, end, radius);
        if (!withFace)
        {
            var otherStart = shared ? end : AddVertex(vertices, new(.2, 0, 0), 1e-7);
            var otherEnd = AddVertex(vertices, new(shared ? 1.2 : .8, 0, 0), 1e-7);
            AddEdge(vertices, edges, otherStart, otherEnd, zone);
        }
        var result = MakeBody(vertices, edges, sheet).GetEdgeClearance(edge);
        await CheckResult(result, expected, native[observation], withFace, radius);
    }

    [Test]
    [Arguments(0, .02, .8, 5e-5, null)]
    [Arguments(1, .08, 1, 5e-5, null)]
    [Arguments(2, .04, 1.5, 5e-5, BrepVertexToleranceIssueKind.ReachesUnrelatedGeometry)]
    [Arguments(3, .11, 1.5, 5e-5, null)]
    [Arguments(4, .11, 2, 5e-5, null)]
    [Arguments(5, .22, 2.2, 5e-5, BrepVertexToleranceIssueKind.ExceedsLimit)]
    [Arguments(6, .085, 1.5, .02, BrepVertexToleranceIssueKind.ClearanceInconclusive)]
    public async Task Should_require_clearance_only_between_the_native_tolerance_limits(int observation, double gap,
        double thresholdMultiple, double zone, BrepVertexToleranceIssueKind? expected)
    {
        var native = (await CurvatureSampleReference.Read())["brep-vertex-tolerance"];
        const double bodyTolerance = 5e-5;
        const double threshold = 1000 * bodyTolerance;
        var tolerance = thresholdMultiple * threshold;
        var vertices = new List<BrepVertex>();
        var sourceStart = AddVertex(vertices, new(.5, gap, 0), tolerance);
        var sourceEnd = AddVertex(vertices, new(1.5, gap, 0), bodyTolerance);
        var otherStart = AddVertex(vertices, default, bodyTolerance);
        var otherEnd = AddVertex(vertices, new(1, 0, 0), bodyTolerance);
        var edges = new List<BrepEdge>();
        AddEdge(vertices, edges, sourceStart, sourceEnd, bodyTolerance);
        var obstacle = AddEdge(vertices, edges, otherStart, otherEnd, zone);
        var body = MakeBody(vertices, edges, null).WithTolerance(bodyTolerance);
        var issues = body.GetVertexToleranceIssues();
        await Assert.That(native[observation]).IsEqualTo(expected switch
        {
            BrepVertexToleranceIssueKind.ExceedsLimit => 1d,
            BrepVertexToleranceIssueKind.ReachesUnrelatedGeometry => 2d,
            BrepVertexToleranceIssueKind.ClearanceInconclusive => 3d,
            _ => 0d,
        });
        await Assert.That(issues.Length).IsEqualTo(expected.HasValue ? 1 : 0);
        if (!expected.HasValue)
            return;
        var issue = issues[0];
        await Assert.That(issue.Kind).IsEqualTo(expected.Value);
        await Assert.That(issue.Vertex).IsEqualTo(sourceStart);
        await Assert.That(issue.Tolerance).IsEqualTo(tolerance);
        await Assert.That(issue.MaximumTolerance).IsEqualTo(2 * threshold);
        await Assert.That(issue.Clearance?.Edge).IsEqualTo(expected == BrepVertexToleranceIssueKind.ExceedsLimit
            ? (BrepEdgeId?)null : obstacle);
    }

    [Test]
    [Arguments(false, false, 0)]
    [Arguments(false, true, 1)]
    [Arguments(true, false, 1)]
    [Arguments(true, true, 0)]
    public async Task Should_measure_each_directed_endpoint_and_its_face_projection(bool reverse, bool atEnd, int endpoint)
    {
        var native = (await CurvatureSampleReference.Read())["brep-edge-use-vertex-gaps"];
        var sheet = MakeSheet();
        var vertices = sheet.Vertices.ToArray();
        vertices[0] = new(new(.08, .03, .06)) { Tolerance = .5 };
        vertices[1] = new(new(.15, -.07, .94)) { Tolerance = .5 };
        var edges = sheet.Edges.ToArray();
        var interval = new ParameterInterval(2, 5);
        edges[0] = edges[0] with
        {
            Curve = new LineSegment3d(default, new(0, 0, 1)).ToBSplineCurve().Reparameterize(interval),
            Interval = interval,
        };
        var uses = sheet.Loops[0].Edges.ToArray();
        if (reverse)
        {
            Array.Reverse(uses);
            for (var i = 0; i < uses.Length; i++)
                uses[i] = uses[i] with { IsReversed = true };
        }
        var body = new Brep(vertices, edges, [new(uses)], sheet.Faces.ToArray(), sheet.Shells.ToArray(),
            sheet.Regions.ToArray(), sheet.Tolerance);
        var gap = body.GetEdgeUseVertexGap(new(new(0), 0, reverse ? 3 : 0, reverse), atEnd);
        await Assert.That(gap.HasValue).IsTrue();
        var result = gap!.Value;
        var offset = 5 * endpoint;
        await Assert.That(result.Vertex.Index).IsEqualTo(endpoint);
        await Assert.That(result.EdgeParameter).IsEqualTo(native[offset]).Within(1e-12);
        await Assert.That(result.EdgeDistance).IsEqualTo(native[offset + 1]).Within(1e-12);
        await Assert.That(result.FaceFoot.HasValue).IsTrue();
        var foot = result.FaceFoot!.Value;
        await Assert.That(foot.Parameters.X).IsEqualTo(native[offset + 2]).Within(1e-9);
        await Assert.That(foot.Parameters.Y).IsEqualTo(native[offset + 3]).Within(1e-9);
        await Assert.That(foot.Distance).IsEqualTo(native[offset + 4]).Within(1e-12);
    }

    [Test]
    public async Task Should_subdivide_a_curve_whose_original_box_overlaps_the_ball()
    {
        var curve = new BSplineCurve(2, [new(-1, 0, 0), new(0, 3, 0), new(1, 0, 0)], [0, 0, 0, 1, 1, 1]);
        var body = new Brep([new(default) { Tolerance = .4 }, new(new(-1, 0, 0)), new(new(1, 0, 0))],
            [new(curve, new(0, 1), new(1), new(2))], [], [], [], [], 1e-7);
        await Assert.That(curve.TryGetCertifiedPieceBounds(new(0, 1), out var whole)).IsTrue();
        await Assert.That(whole.Contains(default(Point3d))).IsTrue();
        await Assert.That(body.GetVertexClearance(new(0)).Status).IsEqualTo(BrepClearanceStatus.Clear);
    }

    [Test]
    public async Task Should_leave_sampled_geometry_undecided_and_honor_cancellation()
    {
        var body = new Brep([new(default) { Tolerance = .02 }, new(new(0, 3, 0)), new(new(1, 3, 0))],
            [new(new SampledLine(), new(0, 1), new(1), new(2)) { Tolerance = .05 }], [], [], [], [], 1e-7);
        var result = body.GetVertexClearance(new(0));
        await Assert.That(result.Status).IsEqualTo(BrepClearanceStatus.Inconclusive);
        await Assert.That(result.Edge).IsEqualTo(new BrepEdgeId(0));
        await Assert.That(result.WitnessDistanceUpperBound).IsNull();

        using var cancellation = new CancellationTokenSource();
        cancellation.Cancel();
        await Assert.That(() => body.GetVertexClearance(new(0), cancellation.Token)).Throws<OperationCanceledException>();
        await Assert.That(() => body.GetEdgeClearance(new(0), cancellation.Token)).Throws<OperationCanceledException>();
    }

    private static async Task CheckResult(BrepClearanceResult result, BrepClearanceStatus expected,
        double native, bool withFace, double radius)
    {
        await Assert.That(result.Status).IsEqualTo(expected);
        await Assert.That(result.Status != BrepClearanceStatus.Clear).IsEqualTo(native != 0);
        if (expected == BrepClearanceStatus.Contact)
        {
            await Assert.That(result.WitnessDistanceUpperBound).IsNotNull();
            await Assert.That(result.WitnessDistanceUpperBound!.Value).IsLessThan(radius);
        }
        else
            await Assert.That(result.WitnessDistanceUpperBound).IsNull();
        if (expected != BrepClearanceStatus.Clear)
        {
            await Assert.That(result.Face.HasValue).IsEqualTo(withFace);
            await Assert.That(result.Edge.HasValue).IsEqualTo(!withFace);
        }
    }

    private static Brep MakeSheet() => BrepPrimitives.CreatePlanarRectangle(
        new PlanarSurface3d(default, new(0, 0, 1), new(1, 0, 0)), new(0, 0, 1, 1));

    private static Brep MakeBody(List<BrepVertex> vertices, List<BrepEdge> edges, Brep? sheet) =>
        new(vertices.ToArray(), edges.ToArray(), sheet?.Loops.ToArray() ?? [], sheet?.Faces.ToArray() ?? [],
            sheet?.Shells.ToArray() ?? [], sheet?.Regions.ToArray() ?? [], 1e-7);

    private static BrepVertexId AddVertex(List<BrepVertex> vertices, Point3d point, double tolerance)
    {
        var id = new BrepVertexId(vertices.Count);
        vertices.Add(new(point) { Tolerance = tolerance });
        return id;
    }

    private static BrepEdgeId AddEdge(List<BrepVertex> vertices, List<BrepEdge> edges,
        BrepVertexId start, BrepVertexId end, double tolerance)
    {
        var id = new BrepEdgeId(edges.Count);
        edges.Add(new(new LineSegment3d(vertices[start.Index].Point, vertices[end.Index].Point),
            new(0, 1), start, end) { Tolerance = tolerance });
        return id;
    }

    private sealed class SampledLine : ICurve3d
    {
        public double DomainStart => 0;
        public double DomainEnd => 1;
        public CurveDerivatives3d EvaluateJet(double parameter, SplineKnotSide side) =>
            new(new(parameter, 3, 0), new(1, 0, 0), default);
    }
}
