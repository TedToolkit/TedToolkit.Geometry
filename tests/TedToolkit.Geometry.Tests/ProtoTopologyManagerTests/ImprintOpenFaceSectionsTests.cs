using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests;

internal sealed class ImprintOpenFaceSectionsTests
{
    private static readonly BrepFaceId Face = new(0);
    private const double Tolerance = 1e-5;

    /// <summary>Matches SolidCore's face point merge and retains the isolated vertex through a Record round trip.</summary>
    [Test]
    public async Task Should_imprint_an_isolated_face_contact_as_a_vertex_loop()
    {
        var source = Rectangle();
        var graph = new ProtoTopologyManager(.01, Tolerance);
        var point = new Point3d(.5, 0, 0);
        var uv = new Point2d(.5, 0);
        var proto = graph.AddVertex(point, Tolerance);
        graph.AddDefinition(proto, new(point, Tolerance, new(source, new(point, 0, face: Face, surfaceParameters: uv))));
        var expected = (await CurvatureSampleReference.Read())["face-section-imprint-isolated-vertex"];

        var result = graph.ImprintFaceSections(source, []);

        await Assert.That(result.Body.Faces.Length).IsEqualTo((int)expected[0]);
        await Assert.That(result.Body.Vertices.Length).IsEqualTo((int)expected[1]);
        await Assert.That(result.Body.Edges.Length).IsEqualTo((int)expected[2]);
        await Assert.That(result.Body.Faces[0].Loops.Length).IsEqualTo((int)expected[3]);
        var vertex = result.Vertices[new(proto, 0, false)];
        await Assert.That(result.Body.GetLoop(result.Body.Faces[0].Loops[1]).Vertex).IsEqualTo(vertex);
        var record = BrepConverter.ToRecord(result.Body);
        record.ValidateTopology();
        var reloaded = BrepConverter.ToKernel(record);
        await Assert.That(reloaded.ClassifyFaceUv(Face, uv).Vertex).IsEqualTo(vertex);
        await Assert.That(reloaded.GetFaceArea(Face)).IsEqualTo(source.GetFaceArea(Face)).Within(1e-12);
    }

    /// <summary>Preserves the modeled rectangle when its only loop is an imprinted vertex.</summary>
    [Test]
    public async Task Should_keep_the_chart_interior_when_a_point_loop_is_its_only_loop()
    {
        var chart = Rectangle();
        var source = new Brep([], [], [], [chart.GetFace(Face).WithLoops([])], chart.Shells.ToArray(), chart.Regions.ToArray());
        var graph = new ProtoTopologyManager(.01, Tolerance);
        var point = new Point3d(.5, 0, 0);
        var uv = new Point2d(.5, 0);
        var proto = graph.AddVertex(point, Tolerance);
        graph.AddDefinition(proto, new(point, Tolerance, new(source, new(point, 0, face: Face, surfaceParameters: uv))));

        var result = graph.ImprintFaceSections(source, []);

        await Assert.That(result.Body.ClassifyFaceUv(Face, uv).Vertex).IsEqualTo(result.Vertices[new(proto, 0, false)]);
        await Assert.That(result.Body.ClassifyFaceUv(Face, new(1, .5)).Location).IsEqualTo(BrepFacePointLocation.Interior);
        await Assert.That(result.Body.GetFaceArea(Face)).IsEqualTo(source.GetFaceArea(Face)).Within(1e-12);
    }

    /// <summary>Joins an interior vertex to another loop with one edge used in both directions by the same face.</summary>
    [Test]
    [Arguments(2d, "boundary-strut")]
    [Arguments(1.5, "interior-strut")]
    public async Task Should_imprint_an_open_section_without_splitting_the_face(double end, string name)
    {
        var first = Rectangle();
        var second = Vertical(0, new(.5, -1, end, 1));
        var graph = new ProtoTopologyManager(.01, Tolerance);
        var found = graph.IntersectFacePair((first, Face), (second, Face), Tolerance);
        await Assert.That(found.Edges.Length).IsEqualTo(1);
        var proto = found.Edges.Span[0];
        var expected = (await CurvatureSampleReference.Read())[$"face-section-imprint-{name}"];

        var edit = graph.ImprintFaceSections(first, found.Edges.Span);

        var edge = edit.Edges[(proto, false)];
        await VerifyTopology(edit.Body, expected, [edge]);
        var uses = edit.Body.GetRadialEdgeUses(edge).ToArray();
        await Assert.That(uses[0].Face).IsEqualTo(uses[1].Face);
        await Assert.That(uses[0].LoopIndex).IsEqualTo(uses[1].LoopIndex);
        await Assert.That(edit.Body.ClassifyFaceUv(Face, new(1, 0)).Edge).IsEqualTo(edge);
        await Assert.That(edit.Body.GetFaceArea(Face)).IsEqualTo(first.GetFaceArea(Face)).Within(1e-12);
        BrepConverter.ToRecord(edit.Body).ValidateTopology();
    }

    /// <summary>Joins an outer trim to a hole, then partitions the joined boundary with a second section.</summary>
    [Test]
    public async Task Should_imprint_an_open_bridge_to_a_hole_and_split_along_the_second_bridge()
    {
        var first = TrimmedFaceSilhouetteTests.HoledBowl();
        var second = Vertical(.5, new(0, -.1, 1, 2));
        var graph = new ProtoTopologyManager(.01, Tolerance);
        var found = graph.IntersectFacePair((first, Face), (second, Face), Tolerance);
        var sections = found.Edges.ToArray().OrderBy(id =>
        {
            var edge = graph.GetEdge(id);
            return edge.Curve.Evaluate(edge.Interval.Midpoint).X;
        }).ToArray();
        await Assert.That(sections.Length).IsEqualTo(2);
        var native = await CurvatureSampleReference.Read();

        var bridge = graph.ImprintFaceSections(first, sections.AsSpan(0, 1));
        var partition = graph.ImprintFaceSections(first, sections);

        await VerifyTopology(bridge.Body, native["face-section-imprint-hole-bridge"], [bridge.Edges[(sections[0], false)]]);
        var edges = sections.Select(id => partition.Edges[(id, false)]).ToArray();
        await VerifyTopology(partition.Body, native["face-section-imprint-hole-bridge-pair"], edges);
        await Assert.That(bridge.Body.ClassifyFaceUv(Face, new(.5, .5)).Location).IsEqualTo(BrepFacePointLocation.Outside);
        for (var i = 0; i < partition.Body.Faces.Length; i++)
            await Assert.That(partition.Body.ClassifyFaceUv(new(i), new(.5, .5)).Location).IsEqualTo(BrepFacePointLocation.Outside);
        var area = partition.Body.GetFaceArea(Face) + partition.Body.GetFaceArea(new(1));
        await Assert.That(area).IsEqualTo(first.GetFaceArea(Face)).Within(1e-6);
        BrepConverter.ToRecord(partition.Body).ValidateTopology();
    }

    private static Brep Rectangle() => BrepPrimitives.CreatePlanarRectangle(
        new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0)), new Bounds2d(0, -1, 2, 1));

    private static Brep Vertical(double y, Bounds2d bounds) => BrepPrimitives.CreatePlanarRectangle(
        new PlanarSurface3d(new(0, y, 0), new(1, 0, 0), new(0, 0, 1)), bounds);

    private static async Task VerifyTopology(Brep body, double[] native, BrepEdgeId[] sections)
    {
        await Assert.That(body.Faces.Length).IsEqualTo((int)native[0]);
        await Assert.That(body.Vertices.Length).IsEqualTo((int)native[1]);
        await Assert.That(body.Edges.Length).IsEqualTo((int)native[2]);
        var faces = Enumerable.Range(0, body.Faces.Length).Select(i =>
            (Loops: body.Faces[i].Loops.Length, Edges: body.GetFaceEdgeIds(new(i)).Length)).Order().ToArray();
        for (var i = 0; i < faces.Length; i++)
            await Assert.That(faces[i]).IsEqualTo(((int)native[3 + 2 * i], (int)native[4 + 2 * i]));
        for (var i = 0; i < sections.Length; i++)
        {
            var uses = body.GetRadialEdgeUses(sections[i]).ToArray();
            await Assert.That(uses.Length).IsEqualTo((int)native[3 + 2 * faces.Length + i]);
            await Assert.That(uses[0].IsUpper).IsNotEqualTo(uses[1].IsUpper);
        }
    }
}
