using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class EdgeTurnTests
{
    private const double Smooth = .5 * Math.PI / 180;

    [Test]
    [Arguments("straight", 1d, 2d, 0d)]
    [Arguments("square", 1d, 0d, 3d)]
    [Arguments("reverse", 1d, -1d, 0d)]
    [Arguments("shallow", 2d, 3d, 1e-10)]
    [Arguments("zero", 0d, 1d, 0d)]
    [Arguments("small", 1e-12, 1d, 0d)]
    [Arguments("nan", double.NaN, 1d, 0d)]
    public async Task Should_measure_the_unsigned_planar_joint_turn(string name, double x, double u, double v)
    {
        var expected = (await Native())[$"joint-{name}"];
        var found = UvCurveOperations.TryGetJointTurn(new(x, 0), new(u, v), out var angle);
        await Assert.That(found).IsEqualTo(expected[0] == 1);
        await Assert.That(angle).IsEqualTo(expected[1]).Within(1e-15);
        var swapped = UvCurveOperations.TryGetJointTurn(new(u, v), new(x, 0), out var reverse);
        await Assert.That(swapped).IsEqualTo(found);
        await Assert.That(reverse).IsEqualTo(angle).Within(1e-15);
    }

    [Test]
    public async Task Should_measure_a_square_turn_and_a_reversal_at_a_box_corner()
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 6, 4);
        var a = Pick(box, new(5, 0, 4));
        var b = Pick(box, new(0, 3, 4));
        var vertex = Shared(box, a, b);
        var reference = await Native();
        await AssertTurn(box, a, b, vertex, reference["corner-square"]);
        await AssertTurn(box, b, a, vertex, reference["corner-square"]);
        await AssertTurn(box, a, a, vertex, reference["corner-reverse"]);
        var unrelated = Enumerable.Range(0, box.Vertices.Length)
            .Select(index => new BrepVertexId(index)).First(id => id != box.GetEdge(a).StartVertex && id != box.GetEdge(a).EndVertex);
        Action invalid = () => box.TryGetEdgeTurn(a, b, unrelated, out _);
        await Assert.That(invalid).Throws<ArgumentException>();
    }

    [Test]
    public async Task Should_follow_a_tangent_arc_without_turning()
    {
        var stadium = BrepPrimitives.CreateLinearSweep([
            Line(new(0, 0), new(20, 0)),
            Arc(new(20, 5, 0), -Math.PI / 2, Math.PI / 2),
            Line(new(20, 10), new(0, 10)),
            Arc(new(0, 5, 0), Math.PI / 2, 3 * Math.PI / 2),
        ], new(0, 0, 1), 4);
        var straight = Pick(stadium, new(10, 0, 4));
        var arc = Pick(stadium, new(25, 5, 4));
        var wall = Pick(stadium, new(20, 0, 2));
        var vertex = Shared(stadium, straight, wall);
        var reference = await Native();
        await AssertTurn(stadium, straight, arc, vertex, reference["corner-tangent"]);
        await AssertTurn(stadium, straight, wall, vertex, reference["corner-wall"]);

        static BSplineCurve Arc(Point3d center, double start, double end) =>
            new CircularArc3d(new Circle3d(Frame3d.Identity.Translate(center.OffsetFrom(default)), 5), start, end).ToBSplineCurve();
    }

    [Test]
    public async Task Should_distinguish_the_inner_and_outer_corners_of_an_L_prism()
    {
        var l = Prism([new(0, 0), new(10, 0), new(10, 4), new(4, 4), new(4, 10), new(0, 10)]);
        var expected = await Native();
        await AssertConvexity(l, Pick(l, new(4, 4, 2.5)), Smooth, expected["convex-inner"]);
        await AssertConvexity(l, Pick(l, new(10, 0, 2.5)), Smooth, expected["convex-outer"]);
    }

    [Test]
    public async Task Should_certify_a_small_crease_only_below_its_angle()
    {
        var a = .3 * Math.PI / 180;
        var kink = Prism([new(0, 0), new(10, 0), new(20, 10 * Math.Tan(a)), new(20, 12), new(0, 12)]);
        var edge = Pick(kink, new(10, 0, 2.5));
        var reference = await Native();
        await AssertConvexity(kink, edge, .2 * Math.PI / 180, reference["convex-kink-below"]);
        await AssertConvexity(kink, edge, Smooth, reference["convex-kink-above"]);
        await AssertConvexity(kink, edge, a - 1e-10, reference["convex-kink-near-below"]);
        await AssertConvexity(kink, edge, a + 1e-10, reference["convex-kink-near-above"]);
        Action invalid = () => kink.GetEdgeConvexityAtVertex(edge, kink.GetEdge(edge).StartVertex!.Value, Math.PI / 2);
        await Assert.That(invalid).Throws<ArgumentOutOfRangeException>();
    }

    [Test]
    public async Task Should_require_an_explicit_end_for_a_closed_rim()
    {
        var cylinder = BrepPrimitives.CreateCylindricalBox(Frame3d.Identity, 7, 1, 3, 0, 360);
        var rim = Pick(cylinder, new(0, 3, 0));
        var vertex = cylinder.GetEdge(rim).StartVertex!.Value;
        await Assert.That(cylinder.GetEdge(rim).EndVertex).IsEqualTo(vertex);
        var reference = await Native();
        var found = cylinder.TryGetEdgeLeavingDirection(rim, vertex, out var direction);
        await AssertVector(found, direction, reference["direction-closed"]);
        await AssertConvexity(cylinder, rim, Smooth, reference["convex-closed"]);
        await AssertConvexity(cylinder, Pick(cylinder, new(3, 0, 3.5)), Smooth, reference["convex-smooth"]);
        var start = cylinder.GetEdgeLeavingDerivative(rim, atStart: true);
        var end = cylinder.GetEdgeLeavingDerivative(rim, atStart: false);
        await Assert.That(start.Dot(end)).IsLessThan(0);
    }

    [Test]
    public async Task Should_certify_convexity_at_both_ends_of_a_rational_sector_rim()
    {
        var sector = BrepPrimitives.CreateCylindricalBox(Frame3d.Identity, 7, 1, 3, 12, 103);
        var midAngle = 57.5 * Math.PI / 180;
        var rim = Pick(sector, new(3 * Math.Cos(midAngle), 3 * Math.Sin(midAngle), 0));
        var reference = await Native();
        await AssertConvexity(sector, rim, Smooth, reference["convex-sector-rim"]);
    }

    [Test]
    public async Task Should_enclose_the_two_spline_normal_limits_when_a_trim_parameter_box_reaches_a_knot()
    {
        var surface = new BSplineSurface(1, 1,
            [new(0, 0, 0), new(0, 1, 0), new(1, 0, 0), new(1, 1, 0), new(2, 0, 1), new(2, 1, 1)],
            [0, 0, 1, 2, 2], [0, 0, 1, 1]);
        var u = new RoundedInterval(Math.BitDecrement(1d), Math.BitIncrement(1d));
        var v = new RoundedInterval(.25, .25);
        var found = SurfaceCertification.TryEncloseNormal(surface, u, v, reversed: true, out var bounds);
        await Assert.That(found).IsTrue();
        var left = new Vector3d(0, 0, -1);
        var right = new Vector3d(1 / Math.Sqrt(2), 0, -1 / Math.Sqrt(2));
        foreach (var normal in new[] { left, right })
        {
            await Assert.That(bounds.X.Low <= normal.X && normal.X <= bounds.X.High).IsTrue();
            await Assert.That(bounds.Y.Low <= normal.Y && normal.Y <= bounds.Y.High).IsTrue();
            await Assert.That(bounds.Z.Low <= normal.Z && normal.Z <= bounds.Z.High).IsTrue();
        }
        await Assert.That(bounds.Z.High).IsLessThan(-.7);
    }

    [Test]
    [Arguments("knot-start", true, 1d, 2d)]
    [Arguments("knot-end", false, 0d, 1d)]
    [Arguments("stationary", true, 0d, 1d)]
    public async Task Should_read_the_derivative_from_inside_a_trimmed_edge(string name, bool atStart, double min, double max)
    {
        var curve = name == "stationary"
            ? new BSplineCurve(2, [default, default, new(2, 0, 0)], [0, 0, 0, 1, 1, 1])
            : new BSplineCurve(1, [default, new(2, 0, 0), new(2, 3, 0)], [0, 0, 1, 2, 2]);
        var wire = new Brep([new(curve.Evaluate(min)), new(curve.Evaluate(max))],
            [new(curve, new(min, max), new(0), new(1))], [], [],
            [new(new(0), [], [new(0)])], [new(true, [new(0)])]);
        var vertex = new BrepVertexId(atStart ? 0 : 1);
        var expected = await Native();
        await AssertVector(true, wire.GetEdgeLeavingDerivative(new(0), atStart), expected[$"jet-{name}"]);
        var found = wire.TryGetEdgeLeavingDirection(new(0), vertex, out var direction);
        await AssertVector(found, direction, expected[$"jet-{name}-direction"]);
        await AssertConvexity(wire, new(0), Smooth, expected[$"jet-{name}-convexity"]);
    }

    private static Task<IReadOnlyDictionary<string, double[]>> Native() =>
        SolidCoreReference.ReadObservations("edge_turns", "TEDTOOLKIT_EDGE_TURNS_REFERENCE");

    private static BSplineCurve Line(Point2d a, Point2d b) =>
        new LineSegment3d(new(a.X, a.Y, 0), new(b.X, b.Y, 0)).ToBSplineCurve();

    private static Brep Prism(Point2d[] points) =>
        BrepPrimitives.CreateLinearSweep(points.Select((a, i) => Line(a, points[(i + 1) % points.Length])).ToArray(),
            new(0, 0, 1), 5);

    private static BrepEdgeId Pick(Brep body, Point3d point) =>
        Enumerable.Range(0, body.Edges.Length).Select(index => new BrepEdgeId(index))
            .MinBy(id => body.ClosestPointOnEdge(id, point)?.Distance ?? double.PositiveInfinity);

    private static BrepVertexId Shared(Brep body, BrepEdgeId first, BrepEdgeId last)
    {
        var a = body.GetEdge(first);
        var b = body.GetEdge(last);
        return new[] { a.StartVertex, a.EndVertex }
            .Single(vertex => vertex.HasValue && (vertex == b.StartVertex || vertex == b.EndVertex))!.Value;
    }

    private static async Task AssertTurn(Brep body, BrepEdgeId a, BrepEdgeId b, BrepVertexId vertex, double[] expected)
    {
        var found = body.TryGetEdgeTurn(a, b, vertex, out var angle);
        await Assert.That(found).IsEqualTo(expected[0] == 1);
        await Assert.That(angle).IsEqualTo(expected[1]).Within(1e-12);
    }

    private static async Task AssertVector(bool found, Vector3d direction, double[] expected)
    {
        await Assert.That(found).IsEqualTo(expected[0] == 1);
        await Assert.That(direction.X).IsEqualTo(expected[1]).Within(1e-14);
        await Assert.That(direction.Y).IsEqualTo(expected[2]).Within(1e-14);
        await Assert.That(direction.Z).IsEqualTo(expected[3]).Within(1e-14);
    }

    private static async Task AssertConvexity(Brep body, BrepEdgeId id, double smooth, double[] expected)
    {
        var edge = body.GetEdge(id);
        var ends = new[] { edge.StartVertex!.Value, edge.EndVertex!.Value };
        for (var i = 0; i < ends.Length; i++)
        {
            var actual = body.GetEdgeConvexityAtVertex(id, ends[i], smooth);
            var status = actual is null ? 0 : actual.Value ? 1 : -1;
            await Assert.That(status).IsEqualTo((int)expected[i]);
        }
    }
}
