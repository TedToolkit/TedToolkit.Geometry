namespace TedToolkit.Geometry.Tests;

internal sealed class EdgeTangencyTests
{
    private const double Smooth = .5 * Math.PI / 180;

    [Test]
    public async Task Should_find_a_square_crease_and_report_limits_it_cannot_certify()
    {
        var body = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 6, 4);
        var edge = Pick(body, new(5, 0, 4));
        var reference = await Native();
        await Compare(body, edge, Smooth, reference["tangent-box"]);
        await Compare(body, edge, Math.PI / 2 + 1e-10, reference["tangent-box-wide"]);
        Action invalid = () => body.GetEdgeTangency(edge, Math.PI);
        await Assert.That(invalid).Throws<ArgumentOutOfRangeException>();
        Action canceled = () => body.GetEdgeTangency(edge, Smooth, new CancellationToken(canceled: true));
        await Assert.That(canceled).Throws<OperationCanceledException>();
    }

    [Test]
    public async Task Should_certify_a_small_crease_against_both_sides_of_the_limit()
    {
        var angle = .3 * Math.PI / 180;
        Point3d[] profile = [new(0, 0, 0), new(10, 0, 0), new(20, 10 * Math.Tan(angle), 0), new(20, 12, 0), new(0, 12, 0)];
        var curves = profile.Select((p, i) => new LineSegment3d(p, profile[(i + 1) % profile.Length]).ToBSplineCurve()).ToArray();
        var body = BrepPrimitives.CreateLinearSweep(curves, new(0, 0, 1), 5);
        var edge = Pick(body, new(10, 0, 2.5));
        var reference = await Native();
        await Compare(body, edge, .2 * Math.PI / 180, reference["tangent-kink-below"]);
        await Compare(body, edge, Smooth, reference["tangent-kink-above"]);
        await Compare(body, edge, angle, reference["tangent-kink-limit"]);
    }

    [Test]
    public async Task Should_distinguish_a_smooth_cylindrical_seam_from_its_rim()
    {
        var cylinder = BrepPrimitives.CreateCylindricalBox(Frame3d.Identity, 7, 1, 3, 0, 360);
        var sector = BrepPrimitives.CreateCylindricalBox(Frame3d.Identity, 7, 1, 3, 12, 103);
        var mid = 57.5 * Math.PI / 180;
        var reference = await Native();
        await Compare(cylinder, Pick(cylinder, new(3, 0, 3.5)), Smooth, reference["tangent-cylinder-seam"]);
        await Compare(cylinder, Pick(cylinder, new(0, 3, 0)), Smooth, reference["tangent-cylinder-rim"]);
        await Compare(sector, Pick(sector, new(3 * Math.Cos(mid), 3 * Math.Sin(mid), 0)), Smooth, reference["tangent-sector-rim"]);
    }

    [Test]
    public async Task Should_return_no_decision_for_a_wire_edge()
    {
        var line = new LineSegment3d(default, new(2, 0, 0));
        var wire = new Brep([new(line.Start), new(line.End)], [new(line, new(0, 1), new(0), new(1))],
            [], [], [new(new(0), [], [new(0)])], [new(true, [new(0)])]);
        var reference = await Native();
        await Compare(wire, new(0), Smooth, reference["jet-knot-start-tangency"]);
        await Compare(wire, new(0), Smooth, reference["jet-stationary-tangency"]);
    }

    [Test]
    public async Task Should_find_an_angular_departure_elsewhere_when_the_middle_is_tangent()
    {
        var sheet = TwistingSheet();
        var result = sheet.GetEdgeTangency(new(1), .08)!.Value;
        await Assert.That(result.Tangency).IsEqualTo(BrepEdgeTangency.NotTangent);
        var station = result.EdgeParameter!.Value;
        await Assert.That(station).IsEqualTo(.5 + .5 * Math.Cos(Math.PI / 10)).Within(1e-15);
        var exactAngle = Math.Atan(Math.Abs(.2 * (station - .5)));
        await Assert.That(result.AngleBoundRadians).IsGreaterThan(.08);
        await Assert.That(result.AngleBoundRadians).IsLessThanOrEqualTo(exactAngle + 1e-14);
        var loose = sheet.GetEdgeTangency(new(1), .11)!.Value;
        await Assert.That(loose.Tangency).IsEqualTo(BrepEdgeTangency.Tangent);
        await Assert.That(loose.AngleBoundRadians).IsGreaterThanOrEqualTo(Math.Atan(.1));
        await Assert.That(loose.AngleBoundRadians).IsLessThanOrEqualTo(.11);
    }

    [Test]
    public async Task Should_leave_a_trim_wholly_outside_its_face_chart_undecided()
    {
        var sheet = TwistingSheet(rightTrimU: 3);
        var result = sheet.GetEdgeTangency(new(1), .11)!.Value;
        await Assert.That(result.Tangency).IsEqualTo(BrepEdgeTangency.Undecided);
        await Assert.That(result.EdgeParameter).IsEqualTo(.5);
    }

    private static Brep TwistingSheet(double rightTrimU = 0)
    {
        Point3d[] points = [new(-1, 0, 0), new(0, 0, 0), new(0, 0, 1), new(-1, 0, 1), new(1, -.1, 0), new(1, .1, 1)];
        var ends = new[] { (0, 1), (1, 2), (2, 3), (3, 0), (1, 4), (4, 5), (5, 2) };
        var edges = ends.Select(pair => new BrepEdge(new LineSegment3d(points[pair.Item1], points[pair.Item2]),
            new(0, 1), new(pair.Item1), new(pair.Item2))).ToArray();
        // Extend both supports past their trims so the full edge is certified within one knot cell.
        var left = new BSplineSurface(1, 1, [new(-2, 0, -1), new(-2, 0, 2), new(1, 0, -1), new(1, 0, 2)],
            [-1, -1, 2, 2], [-1, -1, 2, 2]);
        var right = new BSplineSurface(1, 1, [new(-1, .3, -1), new(-1, -.3, 2), new(2, -.6, -1), new(2, .6, 2)],
            [-1, -1, 2, 2], [-1, -1, 2, 2]);
        BrepLoop leftLoop = new([
            Trim(0, 0, 0, 1, 0), Trim(1, 1, 0, 1, 1), Trim(2, 1, 1, 0, 1), Trim(3, 0, 1, 0, 0),
        ]);
        BrepLoop rightLoop = new([
            Trim(4, 0, 0, 1, 0), Trim(5, 1, 0, 1, 1), Trim(6, 1, 1, 0, 1), Trim(1, rightTrimU, 0, rightTrimU, 1, true),
        ]);
        return new(points.Select(point => new BrepVertex(point)).ToArray(), edges, [leftLoop, rightLoop],
            [new(left, [new(0)]), new(right, [new(1)])],
            [new(new(0), [new(new(0), false), new(new(1), false), new(new(0), true), new(new(1), true)])],
            [new(true, [new(0)])]);

        static BrepEdgeUse Trim(int edge, double u0, double v0, double u1, double v1, bool reverse = false) =>
            new(new(edge), reverse, new LineSegment3d(new(u0, v0, 0), new(u1, v1, 0)));
    }

    private static async Task Compare(Brep body, BrepEdgeId edge, double limit, double[] expected)
    {
        var result = body.GetEdgeTangency(edge, limit);
        await Assert.That(result.HasValue ? (int)result.Value.Tangency + 1 : 0).IsEqualTo((int)expected[0]);
        if (result is not { } decision)
            return;
        if (decision.EdgeParameter is { } at)
            await Assert.That(body.GetEdge(edge).Interval.Contains(at)).IsTrue();
        if (decision.Tangency == BrepEdgeTangency.Tangent)
            await Assert.That(decision.AngleBoundRadians).IsLessThanOrEqualTo(limit);
        if (decision.Tangency == BrepEdgeTangency.NotTangent)
            await Assert.That(decision.AngleBoundRadians).IsGreaterThan(limit);
    }

    private static BrepEdgeId Pick(Brep body, Point3d point) =>
        Enumerable.Range(0, body.Edges.Length).Select(index => new BrepEdgeId(index))
            .MinBy(id => body.ClosestPointOnEdge(id, point)?.Distance ?? double.PositiveInfinity);

    private static Task<IReadOnlyDictionary<string, double[]>> Native() =>
        SolidCoreReference.ReadObservations("edge_turns", "TEDTOOLKIT_EDGE_TURNS_REFERENCE");
}
