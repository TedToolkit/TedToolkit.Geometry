namespace TedToolkit.Geometry.Tests;

internal sealed class BrepBooleanToleranceTests
{
    [Test]
    [Arguments(0, 0, .5, false, 1e-4, true)]
    [Arguments(1, .003, .5, false, 1e-4, true)]
    [Arguments(2, .003, .5, true, 1e-4, false)]
    [Arguments(3, 0, .1, false, 1e-4, true)]
    [Arguments(4, 0, .5, false, .1, false)]
    [Arguments(5, .12, .5, false, 1e-4, false)]
    public async Task Should_keep_only_a_vertex_move_that_covers_all_incident_ends(int index, double shortBy,
        double tolerance, bool shiftTrim, double edgeZone, bool moves)
    {
        var native = (await CurvatureSampleReference.Read())["brep-boolean-tolerances"];
        var body = MakeBody(shortBy, tolerance, shiftTrim, edgeZone);
        var update = body.UpdateTolerancesAfterBoolean();
        var vertex = update.Body.GetVertex(new(0));
        var offset = 8 * index;
        await Assert.That(vertex.Point.OffsetFrom(new(native[offset], native[offset + 1], native[offset + 2])).Length)
            .IsLessThan(1e-11);
        await Assert.That(vertex.Tolerance).IsEqualTo(native[offset + 3]).Within(1e-11);
        await Assert.That(update.Body.GetVertex(new(1)).Tolerance).IsEqualTo(native[offset + 4]).Within(1e-11);
        await Assert.That(update.Body.GetEdge(new(0)).Tolerance).IsEqualTo(native[offset + 5]).Within(1e-11);
        await Assert.That(update.Report.MaximumVertexEdgeGap).IsEqualTo(native[offset + 6]).Within(1e-11);
        await Assert.That(update.Report.MaximumVertexFaceGap).IsEqualTo(native[offset + 7]).Within(1e-11);
        await Assert.That(ReferenceEquals(update.Body, body)).IsEqualTo(!moves);
        await Assert.That(body.GetVertex(new(0)).Point).IsEqualTo(new Point3d(.004, 0, 0));
        await Assert.That(body.GetVertex(new(0)).Tolerance).IsEqualTo(tolerance);
        await Assert.That(body.GetVertex(new(1)).Tolerance).IsEqualTo(1e-4);
        await Assert.That(body.GetEdge(new(0)).Tolerance).IsEqualTo(edgeZone);
    }

    [Test]
    public async Task Should_abort_before_publishing_a_boolean_tolerance_update_when_canceled()
    {
        var body = MakeBody(.003, .5, false, 1e-4);
        using var cancellation = new CancellationTokenSource();
        cancellation.Cancel();
        await Assert.That(() => body.UpdateTolerancesAfterBoolean(cancellation.Token)).Throws<OperationCanceledException>();
        await Assert.That(body.GetVertex(new(0)).Point).IsEqualTo(new Point3d(.004, 0, 0));
        await Assert.That(body.GetVertex(new(1)).Tolerance).IsEqualTo(1e-4);
    }

    private static Brep MakeBody(double shortBy, double tolerance, bool shiftTrim, double edgeZone)
    {
        const double modelZone = 1e-4;
        var sheet = BrepPrimitives.CreatePlanarRectangle(new PlanarSurface3d(default, new(0, 0, 1), new(1, 0, 0)),
            new(0, 0, 1, 1));
        var vertices = sheet.Vertices.ToArray().Select(vertex => vertex with { Tolerance = modelZone }).ToArray();
        vertices[0] = new(new(.004, 0, 0)) { Tolerance = tolerance };
        var edges = sheet.Edges.ToArray().Select(edge => edge with { Tolerance = modelZone }).ToArray();
        edges[0] = edges[0] with { Interval = new(shortBy, 1), Tolerance = edgeZone };
        var uses = sheet.Loops[0].Edges.ToArray();
        if (shiftTrim)
            uses[0] = uses[0] with { ParameterCurve = new LineSegment3d(new(0, .05, 0), new(1, .05, 0)) };
        return new(vertices, edges, [new(uses)], sheet.Faces.ToArray(), sheet.Shells.ToArray(),
            sheet.Regions.ToArray(), modelZone);
    }
}
