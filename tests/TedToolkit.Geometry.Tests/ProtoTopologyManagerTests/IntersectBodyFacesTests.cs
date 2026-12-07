using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests;

internal sealed class IntersectBodyFacesTests
{
    private const double Tolerance = 1e-5;

    [Test]
    [Arguments("corner", false, 1)]
    [Arguments("corner", true, 1)]
    [Arguments("double-loop", false, 2)]
    [Arguments("disjoint", false, 0)]
    public async Task Should_assemble_the_cross_operand_face_pairs_into_the_native_section_loops(string key, bool swap, int cycles)
    {
        var (first, second) = Operands(key);
        var graph = swap ? ProtoTopologyManager.IntersectBodyFaces(second, first, Tolerance)
            : ProtoTopologyManager.IntersectBodyFaces(first, second, Tolerance);
        var reference = (await CurvatureSampleReference.Read())[$"body-face-sections-{key}"];
        var segments = graph.Edges.Select(graph.Topology.GetEdge).ToArray();
        var points = segments.SelectMany(segment => new[] { segment.Start!.Value, segment.End!.Value }).ToHashSet();
        var endpoints = segments.Select(OrderedEndpoints).OrderBy(pair => pair).ToArray();
        var values = new[] { (double)segments.Length, points.Count }.Concat(endpoints.SelectMany(pair => new[]
            { pair.A.X, pair.A.Y, pair.A.Z, pair.B.X, pair.B.Y, pair.B.Z })).ToArray();
        await SurfaceControlNetEditTests.CheckValues(values, reference, 1e-8);
        await Assert.That(graph.IsolatedVertices.IsEmpty).IsTrue();
        await Assert.That(graph.CoincidentFaces.IsEmpty).IsTrue();
        foreach (var point in points)
            await Assert.That(graph.Topology.GetIncidentEdges(point).Length).IsEqualTo(2);
        await Assert.That(CountComponents(graph.Topology, points)).IsEqualTo(cycles);
        foreach (var segment in segments)
        {
            var a = graph.Topology.GetVertex(segment.Start!.Value).Position;
            var b = graph.Topology.GetVertex(segment.End!.Value).Position;
            var start = segment.Curve.Evaluate(segment.Interval.Min);
            var end = segment.Curve.Evaluate(segment.Interval.Max, SplineKnotSide.Left);
            await Assert.That(Math.Max(a.OffsetFrom(start).Length, b.OffsetFrom(end).Length)).IsLessThan(1e-8);
        }
    }

    [Test]
    [Arguments("corner")]
    [Arguments("double-loop")]
    [Arguments("disjoint")]
    public async Task Should_imprint_all_connected_sections_on_both_operands_and_keep_original_volume(string key)
    {
        var (first, second) = Operands(key);
        var graph = ProtoTopologyManager.IntersectBodyFaces(first, second, Tolerance);
        var left = graph.Topology.ImprintFaceSections(graph.First, graph.Edges.AsSpan());
        var right = graph.Topology.ImprintFaceSections(graph.Second, graph.Edges.AsSpan());
        var reference = (await CurvatureSampleReference.Read())[$"body-face-imprint-{key}"];
        await SurfaceControlNetEditTests.CheckValues([left.Body.Faces.Length, left.Body.Edges.Length, left.Body.Vertices.Length,
            right.Body.Faces.Length, right.Body.Edges.Length, right.Body.Vertices.Length], reference, 0);
        await VerifyImprint(graph, left, first, false);
        await VerifyImprint(graph, right, second, true);
    }

    [Test]
    public async Task Should_report_cancellation_before_creating_a_body_intersection_graph()
    {
        var (first, second) = Operands("corner");
        await Assert.That(() => ProtoTopologyManager.IntersectBodyFaces(first, second, Tolerance, new(true)))
            .Throws<OperationCanceledException>();
        await Assert.That(first.Faces.Length).IsEqualTo(6);
        await Assert.That(second.Faces.Length).IsEqualTo(6);
    }

    private static async Task VerifyImprint(ProtoBodyFaceIntersections graph, ProtoFaceSectionImprint imprint, Brep original, bool second)
    {
        await Assert.That(imprint.Edges.Count).IsEqualTo(graph.Edges.Length);
        var body = imprint.Body;
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.CheckTopology()).IsEmpty();
        await Assert.That(body.GetVolume()).IsEqualTo(original.GetVolume()).Within(1e-8);
        await Assert.That(imprint.FaceDescendants.Values.Sum(faces => faces.Length - 1)).IsEqualTo(body.Faces.Length - original.Faces.Length);
        foreach (var section in graph.Edges)
        {
            var edgeId = imprint.Edges[(section, second)];
            var edge = body.GetEdge(edgeId);
            var spatial = BrepCurveGeometry.ToBoundedSpline(edge, 0).Reparameterize(edge.Interval);
            var uses = body.GetRadialEdgeUses(edgeId).ToArray();
            await Assert.That(uses.Length).IsEqualTo(2);
            foreach (var use in uses)
            {
                var face = body.GetFace(use.Face);
                var trim = body.GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
                var parameters = BrepCurveGeometry.ToBoundedSpline(trim.ParameterCurve, edge.Interval, 0).Reparameterize(edge.Interval);
                var certified = spatial.TryBoundLiftGap(parameters, face.NurbsForm, out var gap,
                    edge.Interval, sufficientBound: Tolerance);
                await Assert.That(certified).IsTrue();
                await Assert.That(gap).IsLessThanOrEqualTo(Tolerance);
            }
        }
        var record = BrepConverter.ToRecordWithRadialUses(body);
        var reconstructed = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(reconstructed.GetVolume()).IsEqualTo(body.GetVolume()).Within(1e-8);
    }

    private static ((double X, double Y, double Z) A, (double X, double Y, double Z) B) OrderedEndpoints(ProtoEdge edge)
    {
        var a = Coordinates(edge.Curve.Evaluate(edge.Interval.Min));
        var b = Coordinates(edge.Curve.Evaluate(edge.Interval.Max, SplineKnotSide.Left));
        return a.CompareTo(b) <= 0 ? (a, b) : (b, a);

        static (double X, double Y, double Z) Coordinates(Point3d point) => (Math.Round(point.X, 9), Math.Round(point.Y, 9), Math.Round(point.Z, 9));
    }

    private static int CountComponents(ProtoTopologyManager graph, HashSet<ProtoVertexId> points)
    {
        var visits = new Stack<ProtoVertexId>();
        var count = 0;
        while (points.Count > 0)
        {
            visits.Push(points.First());
            count++;
            while (visits.TryPop(out var here))
            {
                if (!points.Remove(here))
                    continue;
                foreach (var id in graph.GetIncidentEdges(here))
                {
                    var edge = graph.GetEdge(id);
                    visits.Push((edge.Start == here ? edge.End : edge.Start)!.Value);
                }
            }
        }
        return count;
    }

    internal static (Brep First, Brep Second) Operands(string key)
    {
        if (key == "double-loop")
            return (BrepPrimitives.CreateBox(Frame3d.Identity, 6, 6, 2),
                BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(2, 2, -1)), 2, 2, 4));
        return (BrepPrimitives.CreateBox(Frame3d.Identity, 4, 5, 6),
            BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(key == "corner" ? 2 : 30, 3, 4)), 6, 4, 5));
    }
}
