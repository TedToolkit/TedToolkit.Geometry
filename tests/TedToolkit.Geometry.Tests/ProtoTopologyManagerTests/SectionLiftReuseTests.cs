namespace TedToolkit.Geometry.Tests;

internal sealed class SectionLiftReuseTests
{
    private const double Limit = 2e-5;
    private static readonly ParameterInterval IncomingRange = new(0, 1);
    private static readonly ParameterInterval ExistingRange = new(2, 4);

    [Test]
    public async Task Should_certify_the_original_full_run_on_different_surface_charts()
    {
        var source = Surface(0);
        var shifted = Surface(10);
        var guide = Segment(new(.25, .25, 0), new(.75, .75, 0), IncomingRange);
        var trim = Segment(new(.25, .25, 0), new(.75, .75, 0), IncomingRange);
        var retained = new CurveOnSurface(shifted, Segment(new(.25, 10.25, 0), new(.75, 10.75, 0), ExistingRange));
        var reversed = new CurveOnSurface(shifted, Segment(new(.75, 10.75, 0), new(.25, 10.25, 0), ExistingRange));

        await Assert.That(ReferenceEquals(source, shifted)).IsFalse();
        await Assert.That(Proves(source, guide, trim, retained, ExistingRange)).IsTrue();
        await Assert.That(Proves(source, guide, trim, reversed, ExistingRange, reversed: true)).IsTrue();
        await Assert.That(Proves(source, guide, trim, retained, new(2, 3.5))).IsFalse();
    }

    [Test]
    public async Task Should_refuse_separated_geometry_an_interior_bulge_or_a_changed_authored_lift()
    {
        var source = Surface(0);
        var shifted = Surface(10);
        var guide = Segment(new(.25, .25, 0), new(.75, .75, 0), IncomingRange);
        var trim = Segment(new(.25, .25, 0), new(.75, .75, 0), IncomingRange);
        var shiftedTrim = Segment(new(.25, 10.25, 0), new(.75, 10.75, 0), ExistingRange);
        var separated = new CurveOnSurface(Surface(10, height: 4 * Limit), shiftedTrim);
        var bulged = new CurveOnSurface(shifted,
            new BSplineCurve(2, [new(.25, 10.25, 0), new(.5, 10.6, 0), new(.75, 10.75, 0)], [2, 2, 2, 4, 4, 4]));
        var displacedTrim = Segment(new(.25, .35, 0), new(.75, .85, 0), IncomingRange);

        await Assert.That(Proves(source, guide, trim, separated, ExistingRange)).IsFalse();
        await Assert.That(Proves(source, guide, trim, bulged, ExistingRange)).IsFalse();
        await Assert.That(Proves(source, guide, displacedTrim, new(shifted, shiftedTrim), ExistingRange)).IsFalse();
    }

    [Test]
    public async Task Should_refuse_a_whole_paired_path_that_backtracks()
    {
        var guide = new BSplineCurve(3, [new(.25, .5, 0), new(.95, .5, 0), new(.05, .5, 0), new(.75, .5, 0)],
            [0, 0, 0, 0, 1, 1, 1, 1]);
        var parameters = new BSplineCurve(3, [new(.25, 10.5, 0), new(.95, 10.5, 0), new(.05, 10.5, 0), new(.75, 10.5, 0)],
            [2, 2, 2, 2, 4, 4, 4, 4]);

        await Assert.That(guide.EvaluateJet(.5).FirstDerivative.X).IsLessThan(0);
        await Assert.That(Proves(Surface(0), guide, guide, new(Surface(10), parameters), ExistingRange)).IsFalse();
    }

    /// <summary>Limits reuse to the face query reach and caps the existing edge's contribution at the body tolerance.</summary>
    [Test]
    [Arguments(1e-5, 0d, 1e-5, 1e-5, 2e-5)]
    [Arguments(2e-6, 4e-6, 1e-5, 9e-5, 1.4e-5)]
    [Arguments(2e-6, 5e-5, 1e-5, 1e-6, 1.1e-5)]
    public async Task Should_cap_the_lift_reuse_budget(double definition, double face, double body, double edge, double expected)
    {
        await Assert.That(ProtoTopologyManager.GetSectionLiftReuseLimit(definition, face, body, edge))
            .IsEqualTo(expected).Within(1e-18);
    }

    /// <summary>Rejects either endpoint outside its materialized vertex tolerance on a short retained interval.</summary>
    [Test]
    public async Task Should_require_both_materialized_vertices_within_their_endpoint_zones()
    {
        const double tolerance = 1e-6;
        var source = Surface(0);
        var shifted = Surface(10);
        var retained = new CurveOnSurface(shifted, Segment(new(0, 10.5, 0), new(1, 10.5, 0), ExistingRange));
        var range = new ParameterInterval(2.5, 2.5 + 1 / 16384d);
        var start = new BrepVertex(new(.25, .5, 0));
        var end = new BrepVertex(new(.25 + 1 / 32768d, .5, 0));
        var line = Segment(start.Point, end.Point, IncomingRange);
        var outsideStart = new BrepVertex(new(start.Point.X - 2 * tolerance, .5, 0));
        var outsideEnd = new BrepVertex(new(end.Point.X + 2 * tolerance, .5, 0));

        await Assert.That(ProvesWithAnchors(start, end)).IsTrue();
        await Assert.That(ProvesWithAnchors(outsideStart, end)).IsFalse();
        await Assert.That(ProvesWithAnchors(start, outsideEnd)).IsFalse();
        await Assert.That(ProvesWithAnchors(outsideStart with { Tolerance = 3 * tolerance }, end)).IsTrue();

        bool ProvesWithAnchors(BrepVertex a, BrepVertex b) =>
            ProtoTopologyManager.CanReuseSectionLift(line, IncomingRange, line, source, retained, range, reversed: false,
                (a, b), tolerance, Limit, CancellationToken.None);
    }

    [Test]
    public async Task Should_refuse_a_second_edge_between_both_endpoints_on_a_descendant()
    {
        var body = CompetingEdgeTopology();
        BrepEdgeId first = new(0);
        BrepVertexId start = new(0);
        BrepVertexId end = new(1);

        await Assert.That(body.GetRadialEdgeUses(first).Length).IsEqualTo(2);
        await Assert.That(ProtoTopologyManager.IsUniqueSectionLiftEdge(body, [new(0), new(1)], first, start, end)).IsTrue();
        await Assert.That(ProtoTopologyManager.IsUniqueSectionLiftEdge(body, [new(0), new(1), new(2)], first, start, end)).IsFalse();
    }

    private static bool Proves(BSplineSurface source, BSplineCurve guide, ICurve3d trim, CurveOnSurface other,
        ParameterInterval range, bool reversed = false) =>
        ProtoTopologyManager.CanReuseSectionLift(guide, IncomingRange, trim, source, other, range, reversed,
            (new(guide.Evaluate(IncomingRange.Min)), new(guide.Evaluate(IncomingRange.Max))), Limit, Limit, CancellationToken.None);

    private static BSplineSurface Surface(double shift, double height = 0) => new(1, 1,
        [new(0, 0, height), new(0, 1, height), new(1, 0, height), new(1, 1, height)],
        [0, 0, 1, 1], [shift, shift, shift + 1, shift + 1]);

    private static BSplineCurve Segment(Point3d a, Point3d b, ParameterInterval domain) =>
        new(1, [a, b], [domain.Min, domain.Min, domain.Max, domain.Max]);

    private static Brep CompetingEdgeTopology()
    {
        var support = Surface(0);
        Point3d[] points = [new(.25, .5, 0), new(.75, .5, 0), new(.5, .75, 0), new(.5, .25, 0), new(.5, .875, 0)];
        var boundary = Segment(points[0], points[1], IncomingRange);
        BrepEdge[] edges = [new(new CurveOnSurface(support, boundary), IncomingRange, new(0), new(1)),
            Edge(1, 2), Edge(2, 0), Edge(0, 3), Edge(3, 1), Edge(1, 0), Edge(0, 4), Edge(4, 1)];
        BrepLoop[] loops =
        [
            new([Trim(0), Trim(1), Trim(2)]),
            new([Trim(0, reversed: true), Trim(3), Trim(4)]),
            new([Trim(5), Trim(6), Trim(7)]),
        ];
        BrepFace[] faces = [new(support, [new(0)]), new(support, [new(1)]), new(support, [new(2)])];
        return new(points.Select(point => new BrepVertex(point)).ToArray(), edges, loops, faces, [], []);

        BrepEdge Edge(int from, int to) => new(Segment(points[from], points[to], IncomingRange), IncomingRange, new(from), new(to));
        BrepTrim Trim(int edge, bool reversed = false) => new(new(edge), null, reversed, edge == 0 ? boundary : edges[edge].Curve);
    }
}
