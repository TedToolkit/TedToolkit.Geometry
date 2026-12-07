namespace TedToolkit.Geometry.Tests;

internal sealed class IntersectFacePairTests
{
    private const double Tolerance = 1e-5;
    private static readonly BrepFaceId Face = new(0);

    /// <summary>Compares the trimmed spatial runs discovered from two faces with the pinned native face intersection.</summary>
    [Test]
    [Arguments("transverse", false)]
    [Arguments("coplanar", true)]
    [Arguments("spline-hole", false)]
    [Arguments("spline-remapped", true)]
    [Arguments("spline-projective", true)]
    public async Task Should_discover_and_relate_the_same_trimmed_curves_as_solidcore(string name, bool coincident)
    {
        var (first, second) = ReadFaces(name);
        var topology = new ProtoTopologyManager(.01, Tolerance);
        var row = (await CurvatureSampleReference.Read())[$"face-pair-discovery-{name}"];

        var result = topology.IntersectFacePair((first, Face), (second, Face), Tolerance);

        var expected = new List<(Point3d Start, Point3d End)>();
        for (var i = 0; i < (int)row[0]; i++)
        {
            var n = 2 + 6 * i;
            var start = new Point3d(row[n], row[n + 1], row[n + 2]);
            var end = new Point3d(row[n + 3], row[n + 4], row[n + 5]);
            if (!expected.Any(piece => SameEnds(start, end, piece)))
                expected.Add((start, end));
        }
        await Assert.That(result.Edges.Length).IsEqualTo(expected.Count);
        await Assert.That(result.CoincidentFace.HasValue).IsEqualTo(coincident);
        foreach (var id in result.Edges.ToArray())
        {
            var edge = topology.GetEdge(id);
            var start = edge.Curve.Evaluate(edge.Interval.Min, SplineKnotSide.Right);
            var end = edge.Curve.Evaluate(edge.Interval.Max, SplineKnotSide.Left);
            var match = expected.FindIndex(piece => SameEnds(start, end, piece));
            await Assert.That(match).IsGreaterThanOrEqualTo(0);
            expected.RemoveAt(match);
            await Assert.That(topology.GetVertex(edge.Start!.Value).Position.OffsetFrom(start).Length).IsLessThanOrEqualTo(Tolerance);
            await Assert.That(topology.GetVertex(edge.End!.Value).Position.OffsetFrom(end).Length).IsLessThanOrEqualTo(Tolerance);
            await VerifyLifts(first, second, edge);
        }
        await Assert.That(expected.Count).IsEqualTo(0);
        if (result.CoincidentFace is { } face)
            await Assert.That(topology.GetCoincidentEdges(face).SequenceEqual(result.Edges.Span)).IsTrue();
    }

    /// <summary>Keeps a section that reduces to a shared face boundary point as an isolated proto vertex.</summary>
    [Test]
    public async Task Should_relate_an_isolated_point_without_an_edge()
    {
        var first = Sheet(false, default, new(0, -1, 2, 1));
        var second = Sheet(true, default, new(2, -1, 4, 1));
        var topology = new ProtoTopologyManager(.01, Tolerance);

        var result = topology.IntersectFacePair((first, Face), (second, Face), Tolerance);

        var native = (await CurvatureSampleReference.Read())["face-pair-discovery-point"];
        await Assert.That(result.Edges.Length).IsEqualTo((int)native[0]);
        await Assert.That(result.IsolatedVertices.Length).IsEqualTo((int)native[1]);
        var vertex = topology.GetVertex(result.IsolatedVertices.Span[0]).Position;
        await Assert.That(vertex.OffsetFrom(new(native[2], native[3], native[4])).Length).IsLessThan(1e-12);
        await Assert.That(result.CoincidentFace).IsNull();
    }

    /// <summary>Discovers all outer and inner edges of coincident trims on an identical non-affine support.</summary>
    [Test]
    [Arguments(true)]
    [Arguments(false)]
    public async Task Should_keep_the_hole_of_faces_with_the_same_spline_chart(bool shareSurface)
    {
        var first = TrimmedFaceSilhouetteTests.HoledBowl();
        var second = shareSurface
            ? new Brep(first.Vertices.ToArray(), first.Edges.ToArray(), first.Loops.ToArray(),
                first.Faces.ToArray(), first.Shells.ToArray(), first.Regions.ToArray())
            : TrimmedFaceSilhouetteTests.HoledBowl();
        var topology = new ProtoTopologyManager(.01, Tolerance);

        var result = topology.IntersectFacePair((first, Face), (second, Face), Tolerance);

        await Assert.That(result.Edges.Length).IsEqualTo(8);
        await Assert.That(result.IsolatedVertices.IsEmpty).IsTrue();
        await Assert.That(result.CoincidentFace.HasValue).IsTrue();
        await Assert.That(topology.VertexIds.Length).IsEqualTo(8);
        foreach (var vertex in topology.VertexIds.ToArray())
            await Assert.That(topology.GetIncidentEdges(vertex).Length).IsEqualTo(2);
        foreach (var edge in result.Edges.ToArray())
            await VerifyLifts(first, second, topology.GetEdge(edge));
    }

    /// <summary>Leaves the graph empty for faces with separated supports and when cancellation precedes discovery.</summary>
    [Test]
    public async Task Should_preserve_an_empty_graph_when_no_sections_are_discovered()
    {
        var first = Sheet(false, default, new(0, 0, 1, 1));
        var second = Sheet(false, new(0, 0, 1), new(0, 0, 1, 1));
        var topology = new ProtoTopologyManager(.01, Tolerance);

        var result = topology.IntersectFacePair((first, Face), (second, Face), Tolerance);
        await Assert.That(result.Edges.IsEmpty && result.IsolatedVertices.IsEmpty).IsTrue();
        await Assert.That(() => topology.IntersectFacePair((first, Face), (second, Face), Tolerance, new(true)))
            .Throws<OperationCanceledException>();
        await Assert.That(topology.VertexIds.IsEmpty).IsTrue();
    }

    private static (Brep First, Brep Second) ReadFaces(string name) => name switch
    {
        "transverse" => (Sheet(false, default, new(0, -1, 4, 1)), Sheet(true, default, new(1, -1, 3, 1))),
        "coplanar" => (Sheet(false, default, new(0, 0, 2, 2)), Sheet(false, default, new(1, 1, 3, 3))),
        "spline-remapped" => (TrimmedFaceSilhouetteTests.HoledBowl(),
            TrimmedFaceSilhouetteTests.HoledBowl(new(.2, .25, .8, .75), withHole: false, remapChart: true)),
        "spline-projective" => (TrimmedFaceSilhouetteTests.HoledBowl(),
            TrimmedFaceSilhouetteTests.HoledBowl(new(.2, .25, .8, .75), withHole: false, remapChart: true, projectiveChart: true)),
        _ => (TrimmedFaceSilhouetteTests.HoledBowl(), Sheet(true, new(0, .5, 0), new(0, -.1, 1, 2))),
    };

    /// <summary>Preserves rational trim parameters through both coordinate denominators and an interior knot.</summary>
    [Test]
    public async Task Should_map_a_rational_trim_with_both_coordinates_varying()
    {
        var (first, second) = ReadFaces("spline-projective");
        var a = first.GetFace(Face).Surface;
        var b = second.GetFace(Face).Surface;
        var hit = SurfaceIntersections.IntersectSplineSupports(a, a.ActiveSurfaceBounds, b, b.ActiveSurfaceBounds,
            Tolerance, useTrimBoundaries: true);
        var chart = hit.TrimCharts!.Value;
        var source = new BSplineCurve(2, [new(.2, .3, 0), new(.3, .65, 0), new(.55, .7, 0), new(.8, .4, 0)],
            [-3, -3, -3, -.25, 2, 2, 2], [1, .8, 1.5, .7]);

        var target = chart.FirstToSecond(source, default).Single().Target;
        var roundTrip = chart.SecondToFirst(target, default).Single().Target;

        await Assert.That((target.DomainStart, target.DomainEnd)).IsEqualTo((-3d, 2d));
        foreach (var t in new[] { -3, -2.5, -.25, .0, 1.5, 2 })
        {
            var uvA = source.Evaluate(t);
            var uvB = target.Evaluate(t);
            await Assert.That(a.Evaluate(uvA.X, uvA.Y).OffsetFrom(b.Evaluate(uvB.X, uvB.Y)).Length).IsLessThan(1e-12);
            await Assert.That(roundTrip.Evaluate(t).OffsetFrom(uvA).Length).IsLessThan(1e-12);
        }
    }

    /// <summary>Rejects a patch inside the physical hole even though its support coincides with the holed face.</summary>
    [Test]
    public async Task Should_discard_a_remapped_face_inside_a_hole()
    {
        var first = TrimmedFaceSilhouetteTests.HoledBowl();
        var second = TrimmedFaceSilhouetteTests.HoledBowl(new(.45, .45, .55, .55), withHole: false, remapChart: true);
        var topology = new ProtoTopologyManager(.01, Tolerance);

        var result = topology.IntersectFacePair((first, Face), (second, Face), Tolerance);

        var native = (await CurvatureSampleReference.Read())["face-pair-discovery-spline-in-hole"];
        await Assert.That(result.Edges.Length).IsEqualTo((int)native[0]);
        await Assert.That(result.IsolatedVertices.Length).IsEqualTo((int)native[1]);
        await Assert.That(result.CoincidentFace).IsNull();
        await Assert.That(topology.VertexIds.IsEmpty).IsTrue();
    }

    private static Brep Sheet(bool vertical, Point3d origin, Bounds2d domain) =>
        BrepPrimitives.CreatePlanarRectangle(new PlanarSurface3d(origin, new(1, 0, 0),
            vertical ? new(0, 0, 1) : new(0, 1, 0)), domain);

    private static bool SameEnds(Point3d start, Point3d end, (Point3d Start, Point3d End) piece) =>
        start.OffsetFrom(piece.Start).Length <= 2 * Tolerance && end.OffsetFrom(piece.End).Length <= 2 * Tolerance ||
        start.OffsetFrom(piece.End).Length <= 2 * Tolerance && end.OffsetFrom(piece.Start).Length <= 2 * Tolerance;

    private static async Task VerifyLifts(Brep first, Brep second, ProtoEdge edge)
    {
        var definition = edge.Definition!.Value;
        foreach (var fraction in new[] { 0d, .25, .5, .75, 1 })
        {
            var parameter = edge.Interval.Evaluate(fraction);
            var side = fraction == 1 ? SplineKnotSide.Left : SplineKnotSide.Right;
            var spatial = edge.Curve.Evaluate(parameter, side);
            var uvA = definition.FirstTrim!.Evaluate(parameter, side);
            var uvB = definition.SecondTrim!.Evaluate(parameter, side);
            await Assert.That(first.GetFace(Face).Surface.Evaluate(uvA.X, uvA.Y).OffsetFrom(spatial).Length)
                .IsLessThanOrEqualTo(Tolerance);
            await Assert.That(second.GetFace(Face).Surface.Evaluate(uvB.X, uvB.Y).OffsetFrom(spatial).Length)
                .IsLessThanOrEqualTo(Tolerance);
        }
    }
}
