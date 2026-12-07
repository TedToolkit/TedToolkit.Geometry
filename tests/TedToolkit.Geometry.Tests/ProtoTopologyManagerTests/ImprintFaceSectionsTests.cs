namespace TedToolkit.Geometry.Tests;

internal sealed class ImprintFaceSectionsTests
{
    private static readonly BrepFaceId Face = new(0);
    private const double Tolerance = 1e-5;

    /// <summary>Discovers and inserts one section in both sheets and matches SolidCore's face and edge incidence.</summary>
    [Test]
    public async Task Should_imprint_an_intersection_as_a_shared_edge_in_each_operand()
    {
        var a = Horizontal(new(0, -1, 2, 1));
        var b = Vertical(0, new(0, -1, 2, 1));
        var graph = new ProtoTopologyManager(.01, Tolerance);
        var intersection = graph.IntersectFacePair((a, Face), (b, Face), Tolerance);
        var edge = intersection.Edges.Span[0];
        var native = (await CurvatureSampleReference.Read())["face-section-imprint-rectangle"];

        var first = graph.ImprintFaceSections(a, intersection.Edges.Span);
        var second = graph.ImprintFaceSections(b, intersection.Edges.Span);

        await VerifySection(first.Body, first.Edges[(edge, false)], native);
        await VerifySection(second.Body, second.Edges[(edge, true)], native);
        await Assert.That(first.Body.GetFaceArea(Face)).IsEqualTo(2).Within(1e-12);
        await Assert.That(first.Body.GetFaceArea(new(1))).IsEqualTo(2).Within(1e-12);
        await Assert.That(a.Edges.Length).IsEqualTo(4);
        await Assert.That(b.Faces.Length).IsEqualTo(1);
    }

    /// <summary>Preserves a curved section and assigns the existing hole to the correct new region.</summary>
    [Test]
    public async Task Should_split_a_holed_spline_face_and_keep_its_hole()
    {
        var a = TrimmedFaceSilhouetteTests.HoledBowl();
        var b = Vertical(.25, new(0, -.1, 1, 2));
        var graph = new ProtoTopologyManager(.01, Tolerance);
        var intersection = graph.IntersectFacePair((a, Face), (b, Face), Tolerance);
        await Assert.That(intersection.Edges.Length).IsEqualTo(1);
        var edge = intersection.Edges.Span[0];
        var native = (await CurvatureSampleReference.Read())["face-section-imprint-holed-bowl"];

        var result = graph.ImprintFaceSections(a, intersection.Edges.Span);

        await VerifySection(result.Body, result.Edges[(edge, false)], native);
        var holeFace = result.Body.Faces[0].Loops.Length == 2 ? Face : new BrepFaceId(1);
        await Assert.That(result.Body.ClassifyFaceUv(holeFace, new(.5, .5)).Location).IsEqualTo(BrepFacePointLocation.Outside);
        await Assert.That(result.Body.ClassifyFaceUv(holeFace, new(.3, .5)).Location).IsEqualTo(BrepFacePointLocation.Interior);
        var total = result.Body.GetFaceArea(Face) + result.Body.GetFaceArea(new(1));
        await Assert.That(total).IsEqualTo(a.GetFaceArea(Face)).Within(1e-6);
    }

    /// <summary>Finds the correct descendant face for a second section and leaves the source snapshot intact.</summary>
    [Test]
    public async Task Should_route_two_disjoint_transverse_sections_to_their_face_descendants()
    {
        var a = Horizontal(new(0, -1, 2, 1));
        var b = Vertical(-.5, new(0, -1, 2, 1));
        var c = Vertical(.5, new(0, -1, 2, 1));
        var graph = new ProtoTopologyManager(.01, Tolerance);
        var left = graph.IntersectFacePair((a, Face), (b, Face), Tolerance).Edges.Span[0];
        var right = graph.IntersectFacePair((a, Face), (c, Face), Tolerance).Edges.Span[0];

        var result = graph.ImprintFaceSections(a, [left, right]);

        await Assert.That(result.Body.Faces.Length).IsEqualTo(3);
        await Assert.That(result.Body.Edges.Length).IsEqualTo(10);
        await Assert.That(result.Body.GetRadialEdgeUses(result.Edges[(left, false)]).Length).IsEqualTo(2);
        await Assert.That(result.Body.GetRadialEdgeUses(result.Edges[(right, false)]).Length).IsEqualTo(2);
        var areas = Enumerable.Range(0, 3).Select(i => result.Body.GetFaceArea(new(i))).Order().ToArray();
        for (var i = 0; i < areas.Length; i++)
            await Assert.That(areas[i]).IsEqualTo(i == 2 ? 2 : 1).Within(1e-12);
        await Assert.That(a.Faces.Length).IsEqualTo(1);
    }

    /// <summary>Reuses a section already present as a whole boundary edge of one operand.</summary>
    [Test]
    public async Task Should_reuse_the_classified_edge_on_one_operand()
    {
        var a = Horizontal(new(0, 0, 2, 1));
        var b = Vertical(0, new(0, -1, 2, 1));
        var graph = new ProtoTopologyManager(.01, Tolerance);
        var discovery = graph.IntersectFacePair((a, Face), (b, Face), Tolerance);
        var edge = discovery.Edges.Span[0];

        var first = graph.ImprintFaceSections(a, discovery.Edges.Span);
        var second = graph.ImprintFaceSections(b, discovery.Edges.Span);

        await Assert.That(ReferenceEquals(first.Body, a)).IsTrue();
        await Assert.That(first.Edges[(edge, false)]).IsEqualTo(graph.GetEdge(edge).Definition!.Value.Sources!.Value.First.Witness.Edge!.Value);
        await Assert.That(second.Body.Faces.Length).IsEqualTo(2);
    }

    [Test]
    public async Task Should_reuse_an_existing_cut_when_the_same_curve_is_discovered_twice()
    {
        var first = Horizontal(new(0, -1, 2, 1));
        var second = Vertical(0, new(0, -1, 2, 1));
        var graph = new ProtoTopologyManager(.01, Tolerance);
        var section = graph.IntersectFacePair((first, Face), (second, Face), Tolerance).Edges.Span[0];
        var duplicate = graph.AddEdge(graph.GetEdge(section));
        var imprint = graph.ImprintFaceSections(first, [section, duplicate], trackProvenance: true);
        var expected = (await CurvatureSampleReference.Read())["face-section-imprint-rectangle"];
        await VerifySection(imprint.Body, imprint.Edges[(section, false)], expected);
        await Assert.That(imprint.Edges[(section, false)]).IsEqualTo(imprint.Edges[(duplicate, false)]);
        await Assert.That(imprint.Edits!.Faces.Count).IsEqualTo(1);
    }

    [Test]
    [Arguments(16d)]
    [Arguments(1024d)]
    public async Task Should_fit_an_imprinted_uv_endpoint_to_the_boundary_vertex(double drift)
    {
        var first = Horizontal(new(0, -1, 2, 1));
        var second = Vertical(0, new(0, -1, 2, 1));
        var graph = new ProtoTopologyManager(.01, Tolerance);
        var discovered = graph.IntersectFacePair((first, Face), (second, Face), Tolerance).Edges.Span[0];
        var section = graph.GetEdge(discovered);
        var definition = section.Definition!.Value;
        var interval = section.Interval;
        var start = definition.FirstTrim!.Evaluate(interval.Min);
        var end = definition.FirstTrim.Evaluate(interval.Max);
        var resolution = FaceUvRegion.ReadResolution(first.GetFace(Face).Surface.ActiveSurfaceBounds);
        var shifted = new BSplineCurve2d(1, [new(start.X, start.Y + drift * resolution), end],
            [interval.Min, interval.Min, interval.Max, interval.Max]);
        var id = graph.AddEdge(section with { Definition = definition with { FirstTrim = shifted } });
        var imprint = graph.ImprintFaceSections(first, [id]);
        var edge = imprint.Edges[(id, false)];

        var expected = (await CurvatureSampleReference.Read())["face-section-imprint-rectangle"];
        await VerifySection(imprint.Body, edge, expected);
        await Assert.That(imprint.Body.GetEdge(edge).Tolerance).IsGreaterThan(Tolerance);
        foreach (var use in imprint.Body.GetRadialEdgeUses(edge).ToArray())
        {
            var face = imprint.Body.GetFace(use.Face);
            var trim = imprint.Body.GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex).ParameterCurve;
            var result = trim.Evaluate(interval.Min);
            await Assert.That(new Point2d(result.X, result.Y).DistanceTo(start)).IsLessThanOrEqualTo(resolution);
        }
    }

    private static Brep Horizontal(Bounds2d bounds) =>
        BrepPrimitives.CreatePlanarRectangle(new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0)), bounds);

    private static Brep Vertical(double y, Bounds2d bounds) =>
        BrepPrimitives.CreatePlanarRectangle(new PlanarSurface3d(new(0, y, 0), new(1, 0, 0), new(0, 0, 1)), bounds);

    private static async Task VerifySection(Brep body, BrepEdgeId id, double[] native)
    {
        await Assert.That(body.Faces.Length).IsEqualTo((int)native[0]);
        await Assert.That(body.Vertices.Length).IsEqualTo((int)native[1]);
        await Assert.That(body.Edges.Length).IsEqualTo((int)native[2]);
        var uses = body.GetRadialEdgeUses(id).ToArray();
        await Assert.That(uses.Length).IsEqualTo((int)native[3]);
        await Assert.That(uses[0].IsUpper).IsNotEqualTo(uses[1].IsUpper);
        await Assert.That(body.Shells[0].Faces.Length).IsEqualTo(4);
        var regions = Enumerable.Range(0, body.Faces.Length).Select(i =>
            (Loops: body.Faces[i].Loops.Length, Edges: body.GetFaceEdgeIds(new(i)).Length)).Order().ToArray();
        for (var i = 0; i < regions.Length; i++)
            await Assert.That(regions[i]).IsEqualTo(((int)native[4 + 2 * i], (int)native[5 + 2 * i]));
        var edge = body.GetEdge(id);
        foreach (var use in uses)
        {
            var face = body.GetFace(use.Face);
            var trim = body.GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
            foreach (var fraction in new[] { 0d, .25, .5, .75, 1d })
            {
                var uv = trim.ParameterCurve.Evaluate(double.Lerp(trim.ParameterCurve.DomainStart, trim.ParameterCurve.DomainEnd, fraction));
                var point = edge.Curve.Evaluate(edge.Interval.Evaluate(fraction));
                await Assert.That(face.Surface.Evaluate(uv.X, uv.Y).OffsetFrom(point).Length).IsLessThanOrEqualTo(Tolerance);
            }
        }
    }
}
