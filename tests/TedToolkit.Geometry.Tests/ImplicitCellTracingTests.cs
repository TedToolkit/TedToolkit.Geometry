namespace TedToolkit.Geometry.Tests;

internal sealed class ImplicitCellTracingTests
{
    private static readonly Bounds2d Chart = new(-2, 2, 3, 5);
    private static readonly PlanarSurface3d Plane = new(default, new(1, 0, 0), new(0, 1, 0));

    [Test]
    [Arguments("critical-minimum", .3, .65, 1d, 2d, .5)]
    [Arguments("critical-maximum", .4, .55, -1d, -1.5, .3)]
    [Arguments("critical-saddle", .4, .55, 1d, -1.5, .3)]
    [Arguments("critical-free", 1.4, .5, 1d, 1d, 0d)]
    [Arguments("critical-corner", 0d, 1d, 1d, 3d, -.5)]
    [Arguments("critical-degenerate", .4, .55, 1d, 0d, 0d)]
    public async Task Should_match_pinned_critical_counts_positions_and_hessians(string name, double u, double v, double uu, double vv, double uv)
    {
        var expected = (await SplineImplicitFieldTests.ReadObservations())[name];
        var polynomial = Quadric(u, v, uu, vv, uv, name == "critical-free" ? -.1 : 0);
        var classification = polynomial.ClassifyCriticalPoint(out var critical);
        await Assert.That(classification).IsEqualTo((BernsteinCriticalPointKind)expected[0]);
        if (expected.Length == 1)
            return;
        await Assert.That(critical.Parameters.X).IsEqualTo(expected[1]).Within(2e-12);
        await Assert.That(critical.Parameters.Y).IsEqualTo(expected[2]).Within(2e-12);
        await Assert.That(critical.UU).IsEqualTo(expected[3]).Within(2e-12);
        await Assert.That(critical.UV).IsEqualTo(expected[4]).Within(2e-12);
        await Assert.That(critical.VV).IsEqualTo(expected[5]).Within(2e-12);
        await Assert.That(polynomial.Differentiate(SurfaceParameterAxis.U).Evaluate(critical.Parameters.X, critical.Parameters.Y))
            .IsEqualTo(0).Within(2e-12);
        await Assert.That(polynomial.Differentiate(SurfaceParameterAxis.V).Evaluate(critical.Parameters.X, critical.Parameters.Y))
            .IsEqualTo(0).Within(2e-12);
    }

    [Test]
    [Arguments("topology-bowl-touch")]
    [Arguments("topology-corner-touch")]
    [Arguments("topology-separated")]
    public async Task Should_distinguish_a_critical_touch_from_a_separation(string name)
    {
        var expected = (await SplineImplicitFieldTests.ReadObservations())[name];
        var polynomial = name == "topology-corner-touch" ? Quadric(0, 1, 1, 3, -.5, 0) :
            Quadric(.5, .5, 1, 1, 0, name == "topology-separated" ? .08 : 0);
        var piece = HeightPiece(polynomial);
        await Assert.That(piece.TryTraceImplicitCell(Plane, 1e-6, out var trace)).IsTrue();
        await Assert.That(trace!.Sections.Length).IsEqualTo(0);
        await Assert.That(trace.Junctions.Length).IsEqualTo(0);
        await Assert.That(trace.IsolatedContacts.Length).IsEqualTo((int)expected[2]);
        if (trace.IsolatedContacts.Length > 0)
            await CheckUnitParameters(trace.IsolatedContacts.Span[0], expected[0], expected[1]);
    }

    [Test]
    public async Task Should_subdivide_an_open_critical_cell_and_recover_a_closed_contour()
    {
        var expected = (await SplineImplicitFieldTests.ReadObservations())["topology-loop"];
        await Assert.That(expected[2]).IsEqualTo(3d);
        var polynomial = Quadric(.5, .5, 1, 1, 0, -.09);
        var piece = HeightPiece(polynomial);
        await Assert.That(piece.TryTraceImplicitCell(Plane, 1e-6, out var trace)).IsTrue();
        await Assert.That(trace!.IsolatedContacts.Length).IsEqualTo(0);
        await Assert.That(trace.Junctions.Length).IsEqualTo(0);
        var arcs = new List<ReadOnlyMemory<SurfaceIntersectionTracePoint>>();
        foreach (var section in trace.Sections.ToArray())
        {
            var points = new SurfaceIntersectionTracePoint[17];
            for (var j = 0; j < points.Length; j++)
            {
                var uv = section.Evaluate(section.SweepInterval.Evaluate(j / 16d));
                var p = piece.Surface.Evaluate(uv.X, uv.Y);
                await Assert.That(p.Z).IsEqualTo(0).Within(3e-13);
                await Assert.That(double.Hypot(p.X - expected[0], p.Y - expected[1])).IsEqualTo(.3).Within(3e-13);
                points[j] = new(new(p, uv, new(p.X, p.Y)), 0, 0);
            }
            var middle = points[8].Sample.Point;
            var across = new Vector3d(-(middle.Y - .5), middle.X - .5, 0);
            if (points[^1].Sample.Point.OffsetFrom(points[0].Sample.Point).Dot(across) < 0)
                Array.Reverse(points);
            arcs.Add(points);
        }
        var curves = SurfaceIntersections.JoinSplineIntersectionArcs(arcs, [], 1e-10, 1e-6);
        await Assert.That(curves.Length).IsEqualTo(1);
        await Assert.That(curves[0].IsClosed).IsTrue();
        var ring = curves[0].Points.ToArray();
        var length = 0d;
        for (var i = 0; i < ring.Length; i++)
            length += ring[i].Sample.Point.OffsetFrom(ring[(i + 1) % ring.Length].Sample.Point).Length;
        await Assert.That(length).IsEqualTo(.3 * Math.Tau).Within(.004);
    }

    [Test]
    public async Task Should_connect_both_saddle_branches_to_four_pinned_box_exits()
    {
        var expected = (await SplineImplicitFieldTests.ReadObservations())["topology-saddle"];
        await Assert.That(expected[2]).IsEqualTo(2d);
        var piece = HeightPiece(new(1, 1, [.195, -.105, -.455, .245]));
        await Assert.That(piece.TryTraceImplicitCell(Plane, 1e-6, out var trace)).IsTrue();
        await Assert.That(trace!.Junctions.Length).IsEqualTo(1);
        await Assert.That(trace.IsolatedContacts.Length).IsEqualTo(0);
        var junction = trace.Junctions.Span[0];
        await CheckUnitParameters(junction.Parameters, expected[0], expected[1]);
        await Assert.That(junction.BranchExits.Length).IsEqualTo((int)expected[3]);
        var sections = trace.Sections.ToArray();
        await Assert.That(sections.Length).IsEqualTo(4);
        for (var i = 0; i < junction.BranchExits.Length; i++)
        {
            var endpoint = junction.BranchExits.Span[i];
            await CheckUnitParameters(endpoint, expected[4 + 2 * i], expected[5 + 2 * i]);
            await Assert.That(sections.Any(section =>
                section.Evaluate(section.SweepInterval.Min).IsWithinDistanceOf(endpoint, 1e-8) ||
                section.Evaluate(section.SweepInterval.Max).IsWithinDistanceOf(endpoint, 1e-8))).IsTrue();
        }
    }

    [Test]
    [Arguments("topology-repeated-edge", true)]
    [Arguments("topology-two-edges", false)]
    public async Task Should_keep_zero_edges_split_at_the_pinned_meetings(string name, bool tangent)
    {
        var expected = (await SplineImplicitFieldTests.ReadObservations())[name];
        var polynomial = tangent
            ? new BernsteinSurfacePolynomial(1, 1, [-.4, .6, .1, 1.1]).Multiply(new(2, 0, [0, 0, 1]))
            : new BernsteinSurfacePolynomial(1, 1, [-.75, .25, .25, 1.25]).Multiply(new(1, 1, [0, 0, 0, 1]));
        var piece = HeightPiece(polynomial);
        await Assert.That(piece.TryTraceImplicitCell(Plane, 1e-6, out var trace)).IsTrue();
        var sections = trace!.Sections.ToArray();
        await Assert.That(sections.Count(section => section.IsTangent)).IsEqualTo((int)expected[0]);
        await Assert.That(sections.Count(section => !section.IsTangent)).IsEqualTo((int)expected[1] + 1);
        var joins = trace.Junctions.ToArray();
        await Assert.That(joins.Length).IsEqualTo((int)expected[2]);
        for (var i = 0; i < joins.Length; i++)
            await CheckUnitParameters(joins[i].Parameters, expected[3 + 2 * i], expected[4 + 2 * i]);
        foreach (var section in sections)
        for (var j = 0; j <= 8; j++)
        {
            var uv = section.Evaluate(section.SweepInterval.Evaluate(j / 8d));
            await Assert.That(piece.Surface.Evaluate(uv.X, uv.Y).Z).IsEqualTo(0).Within(4e-13);
        }
    }

    [Test]
    public async Task Should_report_a_whole_zero_region_as_unresolved_and_respect_cancellation()
    {
        var piece = HeightPiece(new(1, 1, [0d, 0, 0, 0]));
        await Assert.That(piece.TryTraceImplicitCell(Plane, 1e-6, out var trace)).IsFalse();
        await Assert.That(trace).IsNull();
        using var cancelled = new CancellationTokenSource();
        cancelled.Cancel();
        await Assert.That(() => piece.TryTraceImplicitCell(Plane, 1e-6, out _, cancelled.Token))
            .Throws<OperationCanceledException>();
    }

    [Test]
    [Arguments("direction-plane")]
    [Arguments("direction-extended")]
    [Arguments("direction-parallel")]
    [Arguments("direction-rational")]
    public async Task Should_match_pinned_directional_line_solutions(string name)
    {
        var expected = (await SplineImplicitFieldTests.ReadObservations())[name];
        var tilted = HeightPiece(new(1, 1, [.2, .1, .5, .4]));
        var (piece, line, seed) = name switch
        {
            "direction-plane" => (tilted, new Line3d(new(.7, .3, -.4), new(0, 0, 2)), Chart.Midpoint),
            "direction-extended" => (tilted, new Line3d(new(1.25, -.1, .37), new(0, 0, 1)), Chart.Midpoint),
            "direction-parallel" => (HeightPiece(new(1, 1, [.2, .2, .2, .2])),
                new Line3d(new(.1, .1, .22), new(1, 0, 0)), Chart.Midpoint),
            "direction-rational" => (RationalCell(), new Line3d(new(2, .4, .45), new(-2, 0, 0)), FromUnit(.3, .45)),
            _ => throw new ArgumentOutOfRangeException(nameof(name)),
        };
        await Assert.That(piece.TryIntersectLineFromSeed(line, out var hit, seed)).IsEqualTo(expected[0] == 1);
        if (expected[0] == 0)
            return;
        await CheckUnitParameters(hit.Parameters, expected[1], expected[2]);
        await Assert.That(hit.LineParameter).IsEqualTo(expected[3]).Within(2e-13);
        await Assert.That(hit.Point.OffsetFrom(new(expected[4], expected[5], expected[6])).Length).IsLessThanOrEqualTo(2e-13);
        await Assert.That(hit.Point.OffsetFrom(line.Evaluate(hit.LineParameter)).Length).IsLessThanOrEqualTo(2e-13);
        if (name == "direction-extended")
            await Assert.That(Chart.Contains(hit.Parameters)).IsFalse();
    }

    [Test]
    [Arguments("direction-refine-near", .65004)]
    [Arguments("direction-refine-far", .652)]
    public async Task Should_match_pinned_refinement_and_branch_reach_limit(string name, double v)
    {
        var expected = (await SplineImplicitFieldTests.ReadObservations())[name];
        var flat = HeightPiece(new(1, 1, [0d, 0, 0, 0]));
        var slope = HeightPiece(new(1, 1, [-.65, .35, -.65, .35]));
        var uv = flat.RefineIntersectionParameters(slope, FromUnit(.3, v), new(0, 0, 1));
        await CheckUnitParameters(uv, expected[0], expected[1]);
        if (name == "direction-refine-near")
            await Assert.That(slope.Surface.Evaluate(uv.X, uv.Y).Z).IsEqualTo(0).Within(2e-13);
    }

    private static Point2d FromUnit(double u, double v) => new(Chart.U.Evaluate(u), Chart.V.Evaluate(v));

    private static SplineIntersectionBezierPiece RationalCell()
    {
        var w = Math.Sqrt(.5);
        return new(new BSplineSurface(2, 1,
            [new(1, 0, 0), new(1, 0, 1), new(1, 1, 0), new(1, 1, 1), new(0, 1, 0), new(0, 1, 1)],
            [-2, -2, -2, 3, 3, 3], [2, 2, 5, 5], [1, 1, w, w, 1, 1]), false, false);
    }

    private static async Task CheckUnitParameters(Point2d point, double u, double v)
    {
        await Assert.That((point.X - Chart.Min.X) / Chart.Width).IsEqualTo(u).Within(4e-10);
        await Assert.That((point.Y - Chart.Min.Y) / Chart.Height).IsEqualTo(v).Within(4e-10);
    }

    private static BernsteinSurfacePolynomial Quadric(double u, double v, double uu, double vv, double uv, double shift)
    {
        double[] linear = [0, .5, 1];
        double[] square = [0, 0, 1];
        var coefficients = new double[9];
        for (var i = 0; i < 3; i++)
        for (var j = 0; j < 3; j++)
            coefficients[3 * i + j] = uu * (square[i] - 2 * u * linear[i] + u * u) +
                vv * (square[j] - 2 * v * linear[j] + v * v) + uv * (linear[i] - u) * (linear[j] - v) + shift;
        return new(2, 2, coefficients);
    }

    private static SplineIntersectionBezierPiece HeightPiece(BernsteinSurfacePolynomial polynomial)
    {
        var (du, dv) = (polynomial.DegreeU, polynomial.DegreeV);
        var points = new Point3d[(du + 1) * (dv + 1)];
        for (var i = 0; i <= du; i++)
        for (var j = 0; j <= dv; j++)
        {
            var index = i * (dv + 1) + j;
            points[index] = new((double)i / du, (double)j / dv, polynomial.Coefficients[index]);
        }
        return new(new BSplineSurface(du, dv, points,
            [.. Enumerable.Repeat(Chart.Min.X, du + 1), .. Enumerable.Repeat(Chart.Max.X, du + 1)],
            [.. Enumerable.Repeat(Chart.Min.Y, dv + 1), .. Enumerable.Repeat(Chart.Max.Y, dv + 1)]), false, false);
    }
}
