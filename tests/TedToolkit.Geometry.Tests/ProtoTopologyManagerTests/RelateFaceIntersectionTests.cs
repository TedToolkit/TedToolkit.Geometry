namespace TedToolkit.Geometry.Tests;

internal sealed class RelateFaceIntersectionTests
{
    private const double Tolerance = 1e-5;
    private static readonly Line3d Axis = new(default, new(1, 0, 0));

    /// <summary>Compares edge creation, repeat lookup, both UV traces, and coincident-face incidence with Rust.</summary>
    [Test]
    [Arguments("transverse", false)]
    [Arguments("coincident", true)]
    public async Task Should_relate_only_the_common_intervals_and_keep_both_uv_curves(string name, bool coincident)
    {
        var first = Sheet(reversed: false, horizontal: true, new(0, coincident ? 0 : -1, 4, 1));
        var second = Sheet(reversed: true, horizontal: coincident, new(1, -1, 3, coincident ? 0 : 1));
        var a = Trace(first, false, -1, 5);
        var b = Trace(second, true, -1, 5);
        var topology = new ProtoTopologyManager(.01, Tolerance);

        var result = topology.RelateFaceIntersection(Axis, a, b, Tolerance, coincident);
        var repeated = topology.RelateFaceIntersection(Axis, a, b, Tolerance, coincident);
        var native = (await CurvatureSampleReference.Read())[$"proto-face-pair-{name}"];

        await Assert.That(result.Edges.Length).IsEqualTo((int)native[0]);
        await Assert.That(topology.VertexIds.Length).IsEqualTo((int)native[1]);
        await Assert.That(result.Edges.ToArray().SequenceEqual(repeated.Edges.ToArray())).IsEqualTo(native[3] == 1);
        await Assert.That(result.IsolatedVertices.IsEmpty).IsTrue();
        var id = result.Edges.Span[0];
        var edge = topology.GetEdge(id);
        await Assert.That(edge.OtherCurves.Length + 1).IsEqualTo((int)native[4]);
        await Assert.That(edge.Interval.Min).IsEqualTo(native[5]).Within(1e-12);
        await Assert.That(edge.Interval.Max).IsEqualTo(native[6]).Within(1e-12);
        await Assert.That(topology.GetVertex(edge.Start!.Value).Position.X).IsEqualTo(native[5]).Within(1e-12);
        await Assert.That(topology.GetVertex(edge.End!.Value).Position.X).IsEqualTo(native[6]).Within(1e-12);
        var definition = edge.Definition!.Value;
        await Assert.That(definition.FirstTrim!.Evaluate(2).X).IsEqualTo(native[7]).Within(1e-12);
        await Assert.That(definition.SecondTrim!.Evaluate(2).X).IsEqualTo(native[8]).Within(1e-12);
        await Assert.That(definition.FirstTrim!.Evaluate(1.25).X).IsEqualTo(1.25).Within(1e-12);
        await Assert.That(definition.SecondTrim!.Evaluate(1.25).X).IsEqualTo(2.75).Within(1e-12);
        await Assert.That(edge.StartDefinition.HasValue && edge.EndDefinition.HasValue).IsTrue();
        await Assert.That(result.CoincidentFace.HasValue).IsEqualTo(native[9] == 1);
        if (result.CoincidentFace is { } face)
        {
            await Assert.That(repeated.CoincidentFace).IsEqualTo(face);
            await Assert.That(topology.GetCoincidentEdges(face).SequenceEqual([id])).IsTrue();
        }
    }

    /// <summary>Relates a point shared by two complementary trim intervals without making an edge.</summary>
    [Test]
    public async Task Should_retain_a_point_where_both_faces_end()
    {
        var first = Sheet(false, true, new(0, -1, 2, 1));
        var second = Sheet(true, false, new(0, -1, 2, 1));
        var topology = new ProtoTopologyManager(.01, Tolerance);

        var result = topology.RelateFaceIntersection(Axis, Trace(first, false, -1, 5), Trace(second, true, -1, 5), Tolerance);
        var native = (await CurvatureSampleReference.Read())["proto-face-pair-touch"];

        await Assert.That(result.Edges.Length).IsEqualTo((int)native[0]);
        await Assert.That(result.IsolatedVertices.Length).IsEqualTo((int)native[1]);
        var vertex = result.IsolatedVertices.Span[0];
        await Assert.That(topology.GetVertex(vertex).Position.X).IsEqualTo(native[2]).Within(1e-12);
        await Assert.That(topology.GetIncidentEdges(vertex).IsEmpty).IsTrue();
        var definition = topology.GetDefinitions(vertex)[0];
        await Assert.That(definition.First!.Value.Witness.Edge.HasValue && definition.Second!.Value.Witness.Edge.HasValue).IsTrue();
    }

    /// <summary>Shares the two trim-junction vertices between the adjacent inside and along-edge pieces.</summary>
    [Test]
    public async Task Should_share_vertices_across_a_change_of_boundary_class()
    {
        var first = TrimmedFaceSilhouetteTests.HoledBowl();
        var second = BrepPrimitives.CreateRectangularSplineSheet(first.GetFace(new(0)).Surface, null);
        var uv = new BSplineCurve(1, [new(0, .4, 0), new(1, .4, 0)], [0, 0, 1, 1]);
        var a = new CurveOnSurface(first.GetFace(new(0)).Surface, uv);
        var b = new CurveOnSurface(second.GetFace(new(0)).Surface, uv);
        var topology = new ProtoTopologyManager(.01, Tolerance);

        var result = topology.RelateFaceIntersection(a, new(first, new(0), a), new(second, new(0), b), Tolerance);

        await Assert.That(result.Edges.Length).IsEqualTo(3);
        await Assert.That(result.IsolatedVertices.IsEmpty).IsTrue();
        var end = topology.GetEdge(result.Edges.Span[0]).End;
        var middle = topology.GetEdge(result.Edges.Span[1]);
        await Assert.That(middle.Start).IsEqualTo(end);
        await Assert.That(middle.End).IsEqualTo(topology.GetEdge(result.Edges.Span[2]).Start);
        await Assert.That(middle.Definition!.Value.Sources!.Value.First.Witness.Edge.HasValue).IsTrue();
        await Assert.That(topology.GetIncidentEdges(end!.Value).Length).IsEqualTo(2);
    }

    /// <summary>Keeps partial runs from the same sources as distinct candidates for overlap resolution.</summary>
    [Test]
    public async Task Should_relate_only_overlaps_of_matching_boundary_sources()
    {
        var first = Sheet(false, true, new(0, 0, 4, 1));
        var second = Sheet(true, false, new(0, -1, 4, 1));
        var topology = new ProtoTopologyManager(.01, Tolerance);
        var a = topology.RelateFaceIntersection(Axis, Trace(first, false, .5, 2), Trace(second, true, .5, 2), Tolerance);
        var b = topology.RelateFaceIntersection(Axis, Trace(first, false, 1.5, 3), Trace(second, true, 1.5, 3), Tolerance);
        var touching = topology.RelateFaceIntersection(Axis, Trace(first, false, 3, 3.5), Trace(second, true, 3, 3.5), Tolerance);

        var one = a.Edges.Span[0];
        var two = b.Edges.Span[0];
        await Assert.That(one != two).IsTrue();
        await Assert.That(topology.GetOverlappingEdges(one).SequenceEqual([two])).IsTrue();
        await Assert.That(topology.GetOverlappingEdges(two).SequenceEqual([one])).IsTrue();
        await Assert.That(topology.GetOverlappingEdges(touching.Edges.Span[0]).IsEmpty).IsTrue();
    }

    /// <summary>Prevents a trace from leaving partial topology when its lifted stations disagree with the spatial curve.</summary>
    [Test]
    public async Task Should_leave_the_graph_unchanged_for_a_misaligned_trace()
    {
        var first = Sheet(false, true, new(0, -1, 4, 1));
        var second = Sheet(true, false, new(0, -1, 4, 1));
        var valid = Trace(first, false, 1, 3);
        var wrong = Trace(second, true, 1, 3, .25);
        var topology = new ProtoTopologyManager(.01, Tolerance);

        await Assert.That(() => topology.RelateFaceIntersection(Axis, valid, wrong, Tolerance)).Throws<ArithmeticException>();
        await Assert.That(topology.VertexIds.IsEmpty).IsTrue();
    }

    /// <summary>Uses a certified short spatial interval as a point contact.</summary>
    [Test]
    public async Task Should_keep_a_short_common_interval_as_one_vertex()
    {
        var first = Sheet(false, true, new(0, -1, 4, 1));
        var second = Sheet(true, false, new(0, -1, 4, 1));
        var topology = new ProtoTopologyManager(.01, Tolerance);
        const double end = 2 + 1e-7;

        var result = topology.RelateFaceIntersection(Axis, Trace(first, false, 2, end), Trace(second, true, 2, end), Tolerance);

        await Assert.That(result.Edges.IsEmpty).IsTrue();
        await Assert.That(result.IsolatedVertices.Length).IsEqualTo(1);
        await Assert.That(topology.VertexIds.Length).IsEqualTo(1);
    }

    private static Brep Sheet(bool reversed, bool horizontal, Bounds2d domain) =>
        BrepPrimitives.CreatePlanarRectangle(new PlanarSurface3d(reversed ? new(4, 0, 0) : default,
            new(reversed ? -1 : 1, 0, 0), horizontal ? new(0, 1, 0) : new(0, 0, 1)), domain);

    private static ProtoFaceTrace Trace(Brep face, bool reversed, double start, double end, double shift = 0)
    {
        var u = reversed ? 4 - start + shift : start + shift;
        var v = reversed ? 4 - end + shift : end + shift;
        var uv = new BSplineCurve(1, [new(u, 0, 0), new(v, 0, 0)], [start, start, end, end]);
        return new(face, new(0), new(face.GetFace(new(0)).Surface, uv));
    }
}
