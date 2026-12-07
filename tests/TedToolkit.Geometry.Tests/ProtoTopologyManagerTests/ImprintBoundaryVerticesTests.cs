namespace TedToolkit.Geometry.Tests;

internal sealed class ImprintBoundaryVerticesTests
{
    private const double Tolerance = 1e-5;

    /// <summary>Splits a shared solid edge twice, preserving both faces' trims and all authored radial references.</summary>
    [Test]
    public async Task Should_split_a_manifold_edge_in_both_trim_loops_as_solidcore_does()
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 4, 4, 4);
        var radial = Enumerable.Range(0, box.Edges.Length).Select(i => box.GetRadialEdgeUses(new(i)).ToArray()).ToArray();
        var source = new Brep(box.Vertices.ToArray(), box.Edges.ToArray(), box.Loops.ToArray(), box.Faces.ToArray(),
            box.Shells.ToArray(), box.Regions.ToArray(), radial);
        var id = new BrepEdgeId(0);
        var edge = source.GetEdge(id);
        var graph = new ProtoTopologyManager(.01, Tolerance);
        var end = AddContact(graph, source, id, edge.Interval.Max);
        var high = AddContact(graph, source, id, edge.Interval.Evaluate(.75));
        var low = AddContact(graph, source, id, edge.Interval.Evaluate(.25));
        var duplicate = AddContact(graph, source, id, edge.Interval.Evaluate(.25));
        var expected = (await CurvatureSampleReference.Read())["boundary-imprint-split-box-edge"];

        var result = graph.ImprintBoundaryVertices(source);

        var body = result.Body;
        var children = result.EdgePieces[id];
        await Assert.That(body.Vertices.Length).IsEqualTo((int)expected[0]);
        await Assert.That(body.Edges.Length).IsEqualTo((int)expected[1]);
        await Assert.That(Enumerable.Range(0, body.Faces.Length).Sum(i => body.GetFaceEdgeIds(new(i)).Length))
            .IsEqualTo((int)expected[2]);
        await Assert.That(result.Vertices[duplicate] == result.Vertices[low]).IsEqualTo(expected[3] == 1);
        await Assert.That(result.Vertices[end]).IsEqualTo(edge.EndVertex!.Value);
        await Assert.That(children.Length).IsEqualTo(3);
        await Assert.That(body.GetEdge(children[0]).EndVertex).IsEqualTo(result.Vertices[low]);
        await Assert.That(body.GetEdge(children[1]).EndVertex).IsEqualTo(result.Vertices[high]);
        for (var i = 0; i < children.Length; i++)
        {
            var part = body.GetEdge(children[i]);
            var offset = 4 + 3 * i;
            await Assert.That(part.Interval.Min).IsEqualTo(edge.Interval.Evaluate(expected[offset]));
            await Assert.That(part.Interval.Max).IsEqualTo(edge.Interval.Evaluate(expected[offset + 1]));
            var uses = body.GetRadialEdgeUses(children[i]).ToArray();
            await Assert.That(uses.Length).IsEqualTo((int)expected[offset + 2]);
            await Assert.That(uses.Select(use => (use.Face, use.LoopIndex, use.IsUpper))
                .SequenceEqual(radial[0].Select(use => (use.Face, use.LoopIndex, use.IsUpper)))).IsTrue();
            foreach (var use in uses)
            {
                var face = body.GetFace(use.Face);
                var trim = body.GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
                foreach (var fraction in new[] { 0d, .25, .75, 1d })
                {
                    var uv = trim.ParameterCurve.Evaluate(fraction);
                    var spatial = part.Curve.Evaluate(part.Interval.Evaluate(fraction));
                    await Assert.That(face.Surface.Evaluate(uv.X, uv.Y).OffsetFrom(spatial).Length).IsLessThan(1e-11);
                }
            }
        }
        for (var i = 0; i < body.Edges.Length; i++)
        foreach (var use in body.GetRadialEdgeUses(new(i)).ToArray())
        {
            var face = body.GetFace(use.Face);
            await Assert.That(body.GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex).Edge).IsEqualTo(new BrepEdgeId(i));
        }
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(source.GetEdge(id).Interval).IsEqualTo(edge.Interval);
        await Assert.That(source.Edges.Length).IsEqualTo(12);
    }

    /// <summary>Transfers discovered intersection endpoints into each original sheet's boundary.</summary>
    [Test]
    public async Task Should_materialize_the_endpoints_from_both_face_pair_operands()
    {
        var domain = new Bounds2d(0, -1, 2, 1);
        var a = BrepPrimitives.CreatePlanarRectangle(new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0)), domain);
        var b = BrepPrimitives.CreatePlanarRectangle(new PlanarSurface3d(default, new(1, 0, 0), new(0, 0, 1)), domain);
        var graph = new ProtoTopologyManager(.01, Tolerance);
        var result = graph.IntersectFacePair((a, new(0)), (b, new(0)), Tolerance);
        var edge = graph.GetEdge(result.Edges.Span[0]);

        var first = graph.ImprintBoundaryVertices(a);
        var second = graph.ImprintBoundaryVertices(b);

        await Assert.That(result.Edges.Length).IsEqualTo(1);
        await Assert.That(first.Body.Edges.Length).IsEqualTo(6);
        await Assert.That(second.Body.Edges.Length).IsEqualTo(6);
        foreach (var (vertex, definition) in new[] { (edge.Start!.Value, edge.StartDefinition!.Value), (edge.End!.Value, edge.EndDefinition!.Value) })
        {
            var placedA = first.Body.GetVertex(first.Vertices[new(vertex, definition, false)]);
            var placedB = second.Body.GetVertex(second.Vertices[new(vertex, definition, true)]);
            await Assert.That(placedA.Point.OffsetFrom(placedB.Point).Length).IsLessThan(1e-12);
            await Assert.That(placedA.Point.OffsetFrom(graph.GetVertex(vertex).Position).Length).IsLessThan(1e-12);
        }
    }

    /// <summary>Keeps both children of a split wire in the original shell and supports cancellation before publication.</summary>
    [Test]
    public async Task Should_keep_split_wire_pieces_in_the_same_shell()
    {
        var start = new Point3d(0, 0, 0);
        var end = new Point3d(4, 0, 0);
        var wire = new Brep([new(start), new(end)], [new(new LineSegment3d(start, end), new(0, 1), new(0), new(1))],
            [], [], [new(new(0), [], [new(0)])], [new(true, [new(0)])]);
        var graph = new ProtoTopologyManager(.01, Tolerance);
        var edge = new BrepEdgeId(0);
        var middle = AddContact(graph, wire, edge, .5);

        var result = graph.ImprintBoundaryVertices(wire);

        await Assert.That(result.Body.Shells[0].WireEdges.SequenceEqual(result.EdgePieces[edge])).IsTrue();
        await Assert.That(result.Body.GetVertex(result.Vertices[middle]).Point).IsEqualTo(new Point3d(2, 0, 0));
        await Assert.That(() => graph.ImprintBoundaryVertices(wire, new(true))).Throws<OperationCanceledException>();
        await Assert.That(wire.Shells[0].WireEdges.Length).IsEqualTo(1);
    }

    private static ProtoVertexContactId AddContact(ProtoTopologyManager graph, Brep body, BrepEdgeId edge, double parameter)
    {
        var point = body.GetEdge(edge).Curve.Evaluate(parameter);
        var id = graph.AddVertex(point, Tolerance);
        graph.AddDefinition(id, new(point, Tolerance, new(body, new(point, 0, edge: edge, edgeParameter: parameter))));
        return new(id, 0, false);
    }
}
