namespace TedToolkit.Geometry.Tests;

internal sealed class BrepToleranceGapTests
{
    [Test]
    [Arguments(0, 1e-4, 0, 0, 0, 1e-4, false)]
    [Arguments(1, 1e-4, 1.4e-4, 0, 0, 1e-4, true)]
    [Arguments(2, 1e-4, 2e-4, 2e-4, 4e-4, 4.8e-4, true)]
    [Arguments(3, 1e-4, 1.5e-3, 1.5e-3, 3e-3, 3.6e-3, false)]
    [Arguments(4, 5e-7, 2e-4, 2e-4, 4e-4, 4.8e-4, false)]
    [Arguments(5, 5e-6, 0, 0, 1e-2, 1e-4, false)]
    public async Task Should_apply_the_native_vertex_and_edge_growth_limits(int index, double bodyZone, double start,
        double end, double edge, double vertexZone, bool changes)
    {
        var values = (await CurvatureSampleReference.Read())["brep-tolerance-growth"];
        var offset = 9 * index;
        var body = MakeBody(bodyZone, start, end, edge, vertexZone);
        var audit = body.CheckToleranceGaps();
        var update = body.UpdateTolerances();
        await Assert.That(audit.UnmeasuredGapCount).IsEqualTo(0);
        await Assert.That(update.Report.UnmeasuredGapCount).IsEqualTo(0);
        await Assert.That(audit.Issues.Length).IsEqualTo((int)values[offset]);
        await Assert.That(update.Report.Issues.Length).IsEqualTo((int)values[offset + 1]);
        await Assert.That(audit.CrossedIndividualLimit).IsEqualTo(values[offset + 2] != 0);
        await Assert.That(update.Report.CrossedIndividualLimit).IsEqualTo(values[offset + 3] != 0);
        await Assert.That(audit.MaximumVertexEdgeGap).IsEqualTo(values[offset + 4]).Within(1e-11);
        await Assert.That(audit.MaximumVertexFaceGap).IsEqualTo(values[offset + 5]).Within(1e-11);
        await Assert.That(update.Body.GetVertex(new(0)).Tolerance).IsEqualTo(values[offset + 6]).Within(1e-11);
        await Assert.That(update.Body.GetVertex(new(1)).Tolerance).IsEqualTo(values[offset + 7]).Within(1e-11);
        await Assert.That(update.Body.GetEdge(new(0)).Tolerance).IsEqualTo(values[offset + 8]).Within(1e-11);
        await Assert.That(ReferenceEquals(body, update.Body)).IsEqualTo(!changes);
        await Assert.That(body.GetVertex(new(0)).Tolerance).IsEqualTo(vertexZone);
        await Assert.That(body.GetVertex(new(1)).Tolerance).IsEqualTo(vertexZone);
        await Assert.That(body.GetEdge(new(0)).Tolerance).IsEqualTo(1e-4);
        await Assert.That(update.Body.GetVertex(new(0)).Point).IsEqualTo(body.GetVertex(new(0)).Point);
        await Assert.That(update.Body.GetEdge(new(0)).Curve).IsSameReferenceAs(body.GetEdge(new(0)).Curve);
    }

    [Test]
    [Arguments(0, true, null, true)]
    [Arguments(1, true, 2.3e-4, false)]
    [Arguments(2, true, 5e-4, true)]
    [Arguments(3, false, null, true)]
    [Arguments(4, false, 1.9e-4, false)]
    [Arguments(5, false, 4.5e-4, true)]
    public async Task Should_accept_a_stitched_gap_only_with_clearance(int index, bool vertexGaps, double? obstacle, bool passes)
    {
        var values = (await CurvatureSampleReference.Read())["brep-tolerance-scopes"];
        var (start, end, edge, vertexZone) = vertexGaps ? (1e-4, 0d, 0d, 1.5e-4) : (7.5e-5, 7.5e-5, 1.5e-4, 2e-4);
        var body = MakeBody(1e-4, start, end, edge, vertexZone, obstacle);
        var strict = body.CheckToleranceGaps();
        var stitched = BrepStitcher.IntoShell(body, 0).CheckToleranceGaps();
        var advanced = BrepStitcher.StitchAdvanced(body, 0, new(SplitEdgesAtVertices: false)).CheckToleranceGaps();
        await Assert.That(strict.UnmeasuredGapCount).IsEqualTo(0);
        await Assert.That(stitched.UnmeasuredGapCount).IsEqualTo(0);
        await Assert.That(strict.Passes).IsFalse();
        await Assert.That(stitched.Passes).IsEqualTo(passes);
        await Assert.That(strict.Issues.Length).IsEqualTo((int)values[2 * index]);
        await Assert.That(stitched.Issues.Length).IsEqualTo((int)values[2 * index + 1]);
        await Assert.That(advanced.Issues.Length).IsEqualTo(stitched.Issues.Length);
        if (!passes)
        {
            var issue = stitched.Issues[0];
            await Assert.That(issue.Vertex.HasValue).IsEqualTo(vertexGaps);
            await Assert.That(issue.Clearance).IsEqualTo(BrepClearanceStatus.Contact);
        }
    }

    [Test]
    public async Task Should_report_unavailable_measurements_and_cancel_the_pass()
    {
        var body = MakeBody(1e-4, 0, 0, 0, 1e-4, openEndpoint: true);
        var report = body.CheckToleranceGaps();
        await Assert.That(report.Passes).IsFalse();
        await Assert.That(report.UnmeasuredGapCount).IsEqualTo(2);
        await Assert.That(report.Issues.Length).IsEqualTo(0);

        using var cancellation = new CancellationTokenSource();
        cancellation.Cancel();
        await Assert.That(() => body.CheckToleranceGaps(cancellationToken: cancellation.Token))
            .Throws<OperationCanceledException>();
        await Assert.That(() => body.UpdateTolerances(cancellation.Token)).Throws<OperationCanceledException>();
    }

    [Test]
    public async Task Should_check_the_shared_edge_after_sewing_two_sheets()
    {
        var left = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 2, 2);
        var right = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity.Translate(new(2, 0, 0)), 2, 2);
        var result = BrepStitcher.IntoShell([left, right], .001);
        await Assert.That(result.StitchedEdgeCount).IsEqualTo(1);
        await Assert.That(result.Body.Faces.Length).IsEqualTo(2);
        var report = result.CheckToleranceGaps();
        await Assert.That(report.Passes).IsTrue();
        await Assert.That(report.MaximumEdgeFaceGap).IsEqualTo(0);
    }

    internal static Brep MakeBody(double bodyZone, double start, double end, double edge, double vertexZone,
        double? obstacle = null, bool openEndpoint = false)
    {
        var sheet = BrepPrimitives.CreatePlanarRectangle(new PlanarSurface3d(default, new(0, 0, 1), new(1, 0, 0)),
            new(0, 0, 1, 1));
        var vertices = sheet.Vertices.ToArray().Select(vertex => vertex with { Tolerance = vertexZone }).ToList();
        vertices[0] = new(new(0, start, 0)) { Tolerance = vertexZone };
        vertices[1] = new(new(0, end, 1)) { Tolerance = vertexZone };
        var edges = sheet.Edges.ToArray().Select(boundary => boundary with { Tolerance = 1e-4 }).ToList();
        edges[0] = edges[0] with
        {
            Curve = new LineSegment3d(new(0, edge, 0), new(0, edge, 1)),
            StartVertex = openEndpoint ? null : edges[0].StartVertex,
        };
        if (obstacle is { } y)
        {
            var (a, b) = edge == 0 ? (-.25, .25) : (.2, .8);
            var first = new Point3d(0, y, a);
            var last = new Point3d(0, y, b);
            var index = vertices.Count;
            vertices.Add(new(first) { Tolerance = bodyZone });
            vertices.Add(new(last) { Tolerance = bodyZone });
            edges.Add(new(new LineSegment3d(first, last), new(0, 1), new(index), new(index + 1)) { Tolerance = bodyZone });
        }
        return new(vertices.ToArray(), edges.ToArray(), sheet.Loops.ToArray(), sheet.Faces.ToArray(),
            sheet.Shells.ToArray(), sheet.Regions.ToArray(), bodyZone);
    }
}
