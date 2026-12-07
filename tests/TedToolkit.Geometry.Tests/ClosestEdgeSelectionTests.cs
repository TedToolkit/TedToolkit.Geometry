namespace TedToolkit.Geometry.Tests;

internal sealed class ClosestEdgeSelectionTests
{
    [Test]
    [Arguments("line-trim", 1, 0, 0)]
    [Arguments("competing-edge", 2, 0, .5)]
    [Arguments("tied-edges", 3, -1, 0)]
    public async Task Should_select_the_nearest_modeled_edge_including_trims_and_ties(string name, int count, double x, double y)
    {
        var edges = new[]
        {
            new BrepEdge(new Line3d(default, new(1, 0, 0)), new(2, 5), null, null),
            new BrepEdge(new Line3d(new(0, 2, 0), new(1, 0, 0)), new(-3, 1), null, null),
            new BrepEdge(new Line3d(new(0, -2, 0), new(1, 0, 0)), new(-3, 1), null, null),
        };
        // The coincident vertex does not enter an edge-selection query.
        var target = new Point3d(x, y, 0);
        var body = new Brep([new(target)], edges[..count], [], [], [], []);
        await Check(name, body, target);
    }

    [Test]
    [Arguments("rational-interior", 20d / 9, 2d / 3)]
    [Arguments("rational-trim", 0, 0)]
    public async Task Should_return_the_authored_parameter_on_a_trimmed_rational_edge(string name, double x, double z)
    {
        var curve = new BSplineCurve(2, [new(0, 1, 0), new(4, 1, .5), new(1, 1, 1)],
            [0, 0, 0, 1, 1, 1], [1, 2, 4]);
        var body = new Brep([], [new(curve, new(.15, .8), null, null)], [], [], [], []);
        await Check(name, body, new(x, 0, z));
    }

    [Test]
    public async Task Should_match_an_empty_edge_search_and_reject_a_nonfinite_target()
    {
        var native = await Native();
        var body = new Brep([], [], [], [], [], []);
        await Assert.That(native["empty"].Single()).IsEqualTo(0);
        await Assert.That(body.ClosestEdgeTo(default)).IsNull();
        await Assert.That(() => body.ClosestEdgeTo(new(double.NaN, 0, 0))).Throws<ArgumentException>();
    }

    [Test]
    public async Task Should_use_the_in_domain_side_of_a_discontinuous_trim_endpoint()
    {
        var curve = BSplineCurve.FromControlNet(1, [default, new(1, 0, 0), new(10, 0, 0), new(11, 0, 0)],
            [0, 0, .5, .5, 1, 1]);
        var body = new Brep([], [new(curve, new(0, .5), null, null)], [], [], [], []);
        var hit = body.ClosestEdgeTo(new(2, 0, 0))!.Value;
        await Assert.That(hit.EdgeParameter).IsEqualTo(.5);
        await Assert.That(hit.EdgeSide).IsEqualTo(SplineKnotSide.Left);
        await Assert.That(hit.Point).IsEqualTo(new Point3d(1, 0, 0));
    }

    [Test]
    public async Task Should_reevaluate_a_curve_lifted_from_its_support()
    {
        var surface = new BSplineSurface(1, 1, [default, new(0, 1, 0), new(1, 0, 0), new(1, 1, 0)],
            [0, 0, 1, 1], [0, 0, 1, 1]);
        var parameters = new BSplineCurve(1, [new(0, .5, 0), new(1, .5, 0)], [0, 0, 1, 1]);
        var curve = new CurveOnSurface(surface, parameters);
        var body = new Brep([], [new(curve, new(.25, .75), null, null) { Tolerance = 1e-8 }], [], [], [], []);
        var hit = body.ClosestEdgeTo(new(.45, .75, 0))!.Value;
        await Assert.That(hit.EdgeParameter!.Value).IsEqualTo(.45).Within(1e-9);
        await Assert.That(hit.Point).IsEqualTo(curve.Evaluate(hit.EdgeParameter.Value));
        await Assert.That(hit.Distance).IsEqualTo(.25).Within(1e-9);
    }

    private static async Task Check(string name, Brep body, Point3d target)
    {
        var row = (await Native())[name];
        var hit = body.ClosestEdgeTo(target)!.Value;
        var edge = body.GetEdge(hit.Edge!.Value);
        var parameter = hit.EdgeParameter!.Value;
        await Assert.That(hit.Edge).IsEqualTo(new BrepEdgeId((int)row[0]));
        await Assert.That(parameter).IsEqualTo(row[1]).Within(1e-8);
        await Assert.That(edge.Interval.Contains(parameter)).IsTrue();
        await Assert.That(hit.Point).IsEqualTo(edge.Curve.Evaluate(parameter, hit.EdgeSide!.Value));
        await Assert.That(hit.Point.OffsetFrom(new(row[2], row[3], row[4])).Length).IsLessThan(1e-8);
        await Assert.That(hit.Distance).IsEqualTo(row[5]).Within(1e-8);
    }

    private static Task<IReadOnlyDictionary<string, double[]>> Native() =>
        SolidCoreReference.ReadObservations("closest_edge_selection", "TEDTOOLKIT_CLOSEST_EDGE_SELECTION_REFERENCE");
}
