namespace TedToolkit.Geometry.Tests;

internal sealed class ConcaveFourEdgeCornerTests
{
    [Test]
    [Arguments(2, 1, false)]
    [Arguments(1, 2, false)]
    [Arguments(2, 1, true)]
    [Arguments(1, 1, false)]
    public async Task Should_build_the_two_cross_sections_face_interpolation_and_four_rail_ends(int x, int y, bool reverse)
    {
        var body = SplitTop(LProfile(), x, y);
        var (vertex, alongX, alongY, vertical) = Guides(body);
        var first = reverse ? alongY : alongX;
        var second = reverse ? alongX : alongY;
        var faceGuide = x == y ? second : x > y ? alongX : alongY;
        var otherGuide = faceGuide == first ? second : first;
        var seam = Enumerable.Range(0, body.Edges.Length).Select(i => new BrepEdgeId(i))
            .Single(id => id != first && id != second && id != vertical && Incident(body.GetEdge(id), vertex));
        var topOnGuide = body.GetRadialEdgeUses(faceGuide).ToArray().Select(use => use.Face)
            .Single(id => OnTop(body, id));
        var vertexCount = body.Vertices.Length;
        await Assert.That(body.TryBuildConcaveFourEdgeCorner(vertex, first, second, out var topology, out var failure)).IsTrue();
        await Assert.That(failure).IsNull();
        var corner = topology!;
        await Assert.That((corner.Vertices.Length, corner.Boundary.Length, corner.Rails.Length)).IsEqualTo((3, 3, 4));
        var onFace = corner.Vertices[2];
        await Assert.That(onFace.Face!.Value).IsEqualTo(topOnGuide);
        await Assert.That(onFace.EdgeUse).IsNull();
        var onConvex = onFace.Mate!.Value;
        var onConcave = 1 - onConvex;
        await Assert.That(corner.Vertices[onConvex].Mate!.Value).IsEqualTo(2);
        await Assert.That(corner.Vertices[onConcave].Mate).IsNull();
        var onVertical = corner.Vertices[onConvex].EdgeUse!.Value;
        var onSeam = corner.Vertices[onConcave].EdgeUse!.Value;
        await Assert.That(body.GetRadialEdgeUses(vertical).Contains(onVertical)).IsTrue();
        await Assert.That(body.GetRadialEdgeUses(seam).Contains(onSeam)).IsTrue();
        await Assert.That(onSeam.Face != topOnGuide).IsTrue();
        var rails = corner.Rails;
        foreach (var guide in new[] { first, second })
        {
            var pair = rails.Where(rail => rail.Guide == guide).ToArray();
            await Assert.That(pair.Length).IsEqualTo(2);
            await Assert.That(body.GetRadialEdgeUses(guide).ToArray().Select(use => use.Face).ToHashSet()
                .SetEquals(pair.Select(rail => rail.Support))).IsTrue();
            await Assert.That(pair.Single(rail => !OnTop(body, rail.Support)).Vertex).IsEqualTo(onConvex);
            await Assert.That(pair.Single(rail => OnTop(body, rail.Support)).Vertex).IsEqualTo(guide == faceGuide ? 2 : onConcave);
        }
        for (var i = 0; i < 3; i++)
        {
            var edge = corner.Boundary[i];
            await Assert.That((edge.Start, edge.End)).IsEqualTo(((i + 2) % 3, i));
            if (edge.Start != onConvex && edge.End != onConvex)
            {
                await Assert.That(edge.Guide).IsNull();
                await Assert.That(edge.Face!.Value).IsEqualTo(topOnGuide);
            }
            else
            {
                await Assert.That(edge.Face).IsNull();
                await Assert.That(edge.Guide!.Value).IsEqualTo(i == 1 ? otherGuide : faceGuide);
            }
        }
        await Assert.That(body.Vertices.Length).IsEqualTo(vertexCount);
    }

    [Test]
    public async Task Should_distinguish_adjacent_guides_a_five_edge_fan_and_an_ordinary_four_edge_mitre()
    {
        var body = SplitTop(LProfile(), 2, 1);
        var (vertex, x, y, vertical) = Guides(body);
        await Assert.That(body.TryBuildConcaveFourEdgeCorner(vertex, x, vertical, out var adjacent, out var failure)).IsFalse();
        await Assert.That(adjacent).IsNull();
        await Assert.That(failure!.Value).IsEqualTo(BrepTwoGuideCornerFailure.AdjacentBlendedEdges);
        BrepEdgeId Outside(Brep stock, BrepVertexId v) => Enumerable.Range(0, stock.Edges.Length)
            .Select(i => new BrepEdgeId(i)).First(id => !Incident(stock.GetEdge(id), v));
        await Assert.That(body.TryBuildConcaveFourEdgeCorner(vertex, x, Outside(body, vertex), out var offRing, out failure)).IsFalse();
        await Assert.That(offRing).IsNull();
        await Assert.That(failure!.Value).IsEqualTo(BrepTwoGuideCornerFailure.BlendedEdgeOffRing);
        var five = SplitTop(body, 1, 2);
        var guides = Guides(five);
        await Assert.That(five.TryBuildConcaveFourEdgeCorner(guides.Vertex, guides.X, guides.Y, out var excess, out failure)).IsFalse();
        await Assert.That(excess).IsNull();
        await Assert.That(failure!.Value).IsEqualTo(BrepTwoGuideCornerFailure.MoreThanFourEdges);
        await Assert.That(five.TryBuildConcaveFourEdgeCorner(guides.Vertex, guides.X, Outside(five, guides.Vertex),
            out var notOnFive, out failure)).IsFalse();
        await Assert.That(notOnFive).IsNull();
        await Assert.That(failure!.Value).IsEqualTo(BrepTwoGuideCornerFailure.MoreThanFourEdges);

        var pyramid = BrepPrimitives.CreatePyramid(Frame3d.Identity, 20, 10);
        var apex = Enumerable.Range(0, pyramid.Vertices.Length).Select(i => new BrepVertexId(i))
            .Single(v => pyramid.GetVertex(v).Point.Z == 10);
        var arms = Enumerable.Range(0, pyramid.Edges.Length).Select(i => new BrepEdgeId(i))
            .Where(edge => Incident(pyramid.GetEdge(edge), apex)).ToArray();
        var supports = pyramid.GetRadialEdgeUses(arms[0]).ToArray().Select(use => use.Face).ToHashSet();
        var opposite = arms.Single(id => !pyramid.GetRadialEdgeUses(id).ToArray().Any(use => supports.Contains(use.Face)));
        await Assert.That(pyramid.TryBuildConcaveFourEdgeCorner(apex, arms[0], opposite, out var mitre, out failure)).IsFalse();
        await Assert.That(mitre).IsNull();
        await Assert.That(failure).IsNull();
        using var cancellation = new CancellationTokenSource();
        cancellation.Cancel();
        await Assert.That(() => body.TryBuildConcaveFourEdgeCorner(vertex, x, y, out _, out _, cancellation.Token))
            .Throws<OperationCanceledException>();
    }

    private static Brep LProfile()
    {
        Point2d[] points = [new(0,0), new(4,0), new(4,2), new(2,2), new(2,4), new(0,4)];
        var loop = new PlanarProfileLoop([..points.Select((p,i) => new ProfileLine(p, points[(i+1) % points.Length]))]);
        return BrepPrimitives.CreateProfilePrism(new(loop), Frame3d.Identity, 0, 2);
    }

    private static Brep SplitTop(Brep body, int x, int y)
    {
        var top = Enumerable.Range(0, body.Faces.Length).Select(i => new BrepFaceId(i)).Where(id => OnTop(body, id)).ToArray();
        var cutter = new PlanarSurface3d(new(2, 2, 2), new(x, y, 0), new(0, 0, 1));
        return body.SplitFaces(top, [(cutter, new Bounds2d(-4, -1, 4, 1))])!.Value.Body;
    }

    private static bool OnTop(Brep body, BrepFaceId face) => body.GetFace(face).Surface.ControlPoints.ToArray().All(p => p.Z == 2);

    private static bool Incident(BrepEdge edge, BrepVertexId vertex) => edge.StartVertex == vertex || edge.EndVertex == vertex;

    private static (BrepVertexId Vertex, BrepEdgeId X, BrepEdgeId Y, BrepEdgeId Vertical) Guides(Brep body)
    {
        var v = Enumerable.Range(0, body.Vertices.Length).Select(i => new BrepVertexId(i)).Single(id => body.GetVertex(id).Point == new Point3d(2,2,2));
        var arms = Enumerable.Range(0, body.Edges.Length).Select(i => new BrepEdgeId(i)).Where(id => Incident(body.GetEdge(id),v)).ToArray();
        BrepEdgeId Toward(Point3d point) => arms.Single(id =>
        {
            var e = body.GetEdge(id);
            return body.GetVertex((e.StartVertex == v ? e.EndVertex : e.StartVertex)!.Value).Point == point;
        });
        return (v, Toward(new(4,2,2)), Toward(new(2,4,2)), Toward(new(2,2,0)));
    }
}
