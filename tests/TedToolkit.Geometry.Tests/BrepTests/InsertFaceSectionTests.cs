namespace TedToolkit.Geometry.Tests.BrepTests;

internal sealed class InsertFaceSectionTests
{
    /// <summary>Covers the roundoff-sized end of an imprinted edge without moving the vertex or raising a model-sized gap.</summary>
    [Test]
    [Arguments(44, false, true)]
    [Arguments(45, true, true)]
    [Arguments(20, false, false)]
    public async Task Should_cover_only_roundoff_in_the_authored_imprint_vertex_zone(int shiftExponent, bool fartherIncidentEdge, bool covered)
    {
        const double tolerance = 1e-5;
        var plane = new PlanarSurface3d(new Point3d(10, 20, 30), new(1, 0, 0), new(0, 1, 0));
        var sheet = BrepPrimitives.CreatePlanarRectangle(plane, new(0, 0, 2, 2));
        var face = new BrepFaceId(0);
        var support = sheet.GetFace(face).Surface;
        var start = FindVertex(new(10, 20, 30));
        var end = FindVertex(new(12, 22, 30));
        var trim = new LineSegment3d(default, new(2, 2, 0)).ToBSplineCurve();
        var curve = new CurveOnSurface(support,
            new LineSegment3d(default, new(2 - Math.ScaleB(1, -shiftExponent), 2, 0)).ToBSplineCurve());
        var interval = new ParameterInterval(0, 1);
        var endpoint = curve.Evaluate(interval.Max, SplineKnotSide.Left);
        var gap = endpoint.OffsetFrom(sheet.GetVertex(end).Point).Length;
        var authored = 1.5 * gap;
        var vertices = sheet.Vertices.ToArray();
        vertices[start.Index] = vertices[start.Index] with { Tolerance = 2 * tolerance };
        vertices[end.Index] = vertices[end.Index] with { Tolerance = authored };
        var edges = sheet.Edges.ToArray();
        var maximum = gap;
        if (fartherIncidentEdge)
        {
            var index = Array.FindIndex(edges, candidate => candidate.EndVertex == end);
            var edge = edges[index];
            var vertex = vertices[end.Index].Point;
            var farther = new Point3d(vertex.X - Math.ScaleB(1, 1 - shiftExponent), vertex.Y, vertex.Z);
            edges[index] = edge with { Curve = new LineSegment3d(edge.Curve.Evaluate(edge.Interval.Min), farther) };
            maximum = farther.OffsetFrom(vertex).Length;
            await Assert.That(maximum).IsGreaterThan(gap);
        }
        var source = new Brep(vertices, edges, sheet.Loops.ToArray(), sheet.Faces.ToArray(),
            sheet.Shells.ToArray(), sheet.Regions.ToArray(), tolerance: tolerance);

        var split = source.InsertFaceSection(face, new(curve, interval, start, end) { Tolerance = tolerance },
            trim, tolerance, CancellationToken.None, fitSectionEndpoints: true);

        await Assert.That(gap).IsGreaterThan(authored / 2);
        await Assert.That(split.NewFace.HasValue).IsTrue();
        await Assert.That(split.Body.GetEdge(split.Edge).Curve).IsEqualTo(curve);
        await Assert.That(split.Body.GetEdge(split.Edge).Interval).IsEqualTo(interval);
        await Assert.That(split.Body.GetVertex(start).Tolerance).IsEqualTo(2 * tolerance);
        await Assert.That(split.Body.GetVertex(end).Point).IsEqualTo(source.GetVertex(end).Point);
        await Assert.That(source.GetVertex(end).Tolerance).IsEqualTo(authored);
        var zone = split.Body.GetVertex(end).Tolerance;
        if (covered)
        {
            await Assert.That(zone / 2).IsGreaterThanOrEqualTo(maximum);
            await Assert.That(zone / (2 * maximum)).IsEqualTo(1).Within(1e-12);
        }
        else
            await Assert.That(zone).IsEqualTo(authored);

        BrepVertexId FindVertex(Point3d point) =>
            new(Enumerable.Range(0, sheet.Vertices.Length).Single(i => sheet.GetVertex(new(i)).Point == point));
    }
}
