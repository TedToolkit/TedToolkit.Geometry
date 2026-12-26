using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.PlanarProfileOperationsTests;

internal sealed class PlanarEdgeFittingTests
{
    private static readonly FrameRecord XY = new(default, new(1, 0, 0), new(0, 1, 0));
    private static readonly Frame3d Target = Frame3d.Identity.Translate(new(1, -2, 5));

    [Test]
    [Arguments("hexagon")]
    [Arguments("tight-circle")]
    [Arguments("circle")]
    [Arguments("reversed-circle")]
    [Arguments("double-winding")]
    [Arguments("uneven-circle")]
    [Arguments("deviant-node")]
    [Arguments("joined-square")]
    [Arguments("square-corner")]
    [Arguments("clamped-join")]
    [Arguments("empty")]
    public async Task Should_fit_only_complete_circles_and_join_original_straight_runs(string name)
    {
        var input = FitInput(name);
        var tolerance = name switch { "tight-circle" => .001, "uneven-circle" => 2, "hexagon" => 1, _ => .2 };
        var result = PlanarProfileOperations.FitLoop(input, tolerance, 1e-6);
        var values = new List<double> { result.Segments.Length };
        foreach (var piece in result.Segments)
        {
            if (piece is ProfileLineRecord line)
                values.AddRange([0, line.Start.X, line.Start.Y, line.End.X, line.End.Y]);
            else if (piece is ProfileArcRecord arc)
                values.AddRange([1, arc.Center.X, arc.Center.Y, arc.Radius, arc.StartAngleRadians, arc.SweepRadians]);
            else
                throw new InvalidOperationException("Unexpected fitted section definition.");
        }
        await Compare($"profile-fit-{name}", values);

        if (name == "joined-square")
        {
            var nodes = input.Select(p => new Point2d(p.X, p.Y)).ToArray();
            var corners = PlanarProfileFitting.JoinStraightRuns(nodes, 1e-6);
            await Assert.That(corners.SequenceEqual([new(10, 0), new(10, 10), new(0, 10), new(0, 0)])).IsTrue();
        }
        if (name == "clamped-join")
            await Assert.That(result.Segments.OfType<ProfileLineRecord>().Any(line => line.Start == new Coordinate2(2, 0))).IsTrue();
    }

    [Test]
    public async Task Should_match_tapered_flange_end_thicknesses()
    {
        var values = new List<double>();
        foreach (var (inside, middle, slope) in new[] { (8d, 2d, 0d), (8d, 2d, 5d), (8d, 2d, -5d), (0d, 3d, 25d) })
        {
            var (toe, root) = PlanarProfileOperations.GetTaperedFlangeThicknesses(inside, middle, slope);
            values.AddRange([toe, root]);
        }
        await Compare("profile-fit-flange", values);
    }

    [Test]
    [Arguments("line")]
    [Arguments("circle")]
    [Arguments("arc")]
    [Arguments("flat-spline")]
    [Arguments("reversed-spline")]
    [Arguments("tilted-spline")]
    [Arguments("tilted-parallel-refusal")]
    [Arguments("end-gap")]
    [Arguments("low-weight")]
    public async Task Should_read_analytic_shapes_or_the_exact_selected_spline_interval(string name)
    {
        var (source, interval) = CurveInput(name);
        var reversed = name == "reversed-spline";
        var requireParallel = name is not ("line" or "arc" or "circle" or "tilted-spline");
        var parameters = reversed ? (interval.Max, interval.Min) : (interval.Min, interval.Max);
        var endpoints = (source.Evaluate(parameters.Item1), source.Evaluate(parameters.Item2));
        if (name == "end-gap")
            endpoints.Item1 = endpoints.Item1.Along(new(1, 0, 0), .002);
        var read = CurveOperations.ReadPlanarPiece(CurveConverter.ToRecord(source), interval, Target,
            new(reversed, requireParallel, 1e-6), endpoints);
        var portable = JsonSerializer.Deserialize<PlanarCurvePieceRecord?>(JsonSerializer.Serialize(read));
        var values = new List<double>();
        switch (portable)
        {
            case PlanarCurvePieceRecord.Segment { Geometry: ProfileLineRecord line }:
                values.AddRange([1, 0, line.Start.X, line.Start.Y, line.End.X, line.End.Y]);
                break;
            case PlanarCurvePieceRecord.Segment { Geometry: ProfileArcRecord arc }:
                values.AddRange([1, 1, arc.Center.X, arc.Center.Y, arc.Radius, arc.StartAngleRadians, arc.SweepRadians]);
                break;
            case PlanarCurvePieceRecord.Spline spline:
                values.AddRange([1, 2, spline.Degree, spline.Controls.Length, spline.Weights.Length]);
                values.AddRange(spline.Knots);
                foreach (var p in spline.Controls)
                    values.AddRange([p.X, p.Y]);
                values.AddRange(spline.Weights);
                await CompareSplineShape(spline, source, interval, reversed);
                break;
            case null:
                values.Add(0);
                break;
            default:
                throw new InvalidOperationException("Unexpected planar piece.");
        }
        await Compare($"planar-read-{name}", values);
    }

    [Test]
    public async Task Should_return_batch_in_selection_order_and_validate_portable_ids()
    {
        var box = BrepPrimitives.CreateBox(default, 4, 3, 2);
        var record = BrepConverter.ToRecord(box);
        var horizontal = FindEdge(record, (a, b) => Math.Abs(a.X - b.X) > 1 && a.Y == 0 && a.Z == 0);
        var vertical = FindEdge(record, (a, b) => Math.Abs(a.Z - b.Z) > 1 && a.X == 0 && a.Y == 0);
        var read = BrepOperations.ReadPlanarEdges(record, [vertical, horizontal, vertical], XY);
        await Assert.That(read.Tolerance!.Value).IsEqualTo(box.GetPlanarEdgesTolerance());
        await Assert.That(() => BrepOperations.ReadPlanarEdges(record, [new(record.Edges.Length)], XY)).Throws<ArgumentOutOfRangeException>();
        var values = new List<double> { read.Tolerance!.Value, 1 };
        foreach (var result in read.Pieces)
        {
            if (result is PlanarCurvePieceRecord.Spline spline)
                values.AddRange([2, spline.Degree, spline.Controls[0].X, spline.Controls[0].Y, spline.Controls[1].X, spline.Controls[1].Y]);
            else if (result is PlanarCurvePieceRecord.Segment { Geometry: ProfileLineRecord line })
                values.AddRange([0, Math.Min(line.Start.X, line.End.X), Math.Min(line.Start.Y, line.End.Y),
                    Math.Max(line.Start.X, line.End.X), Math.Max(line.Start.Y, line.End.Y)]);
            else
                throw new InvalidOperationException("Missing box edge.");
        }
        await Compare("planar-read-box-batch", values);
        await Assert.That(box.ReadPlanarEdges([new(-1)], default).Pieces[0]).IsNull();
        var noEdges = new Brep([], [], [], [], [], []);
        await Assert.That(noEdges.ReadPlanarEdges([], default).Tolerance).IsNull();
        await Assert.That(() => box.ReadPlanarEdges([], default, new(true))).Throws<OperationCanceledException>();
    }

    [Test]
    public async Task Standalone_tolerance_should_match_the_native_box_query_and_use_actual_subunit_scale()
    {
        // SolidCraft's loopback::a_held_body_is_drawn_counted_and_picked_as_solidcore_draws_it_with_no_record.
        var box = BrepPrimitives.CreateBox(default, 10, 20, 30);
        await AssertTolerance(box, Math.Sqrt(1400) * 1e-7 * 10, Math.Sqrt(1400) * 1e-7 * 10);

        var small = BrepPrimitives.CreateBox(default, .4, .3, .2).WithTolerance(.001);
        await AssertTolerance(small, Math.Sqrt(.29) * 1e-7 * 10, 1e-6);

        var tiny = BrepPrimitives.CreateBox(default, .001, .002, .003);
        await AssertTolerance(tiny, 1e-8, 1e-6);
        await Assert.That(() => box.GetPlanarEdgesTolerance(new(true))).Throws<OperationCanceledException>();
        await Assert.That(() => BrepOperations.GetPlanarEdgesTolerance(BrepConverter.ToRecord(box), new(true)))
            .Throws<OperationCanceledException>();
    }

    [Test]
    public async Task Standalone_tolerance_should_include_quarter_samples_of_closed_and_trimmed_curves()
    {
        var circle = new Circle3d(default, 4);
        var ring = new Brep([new(circle.Evaluate(0))], [new(circle, new(0, Math.Tau), new(0), new(0))], [], [],
            [new(new(0), [], [new(0)])], [new(true, [new(0)])]);
        // The seam contributes one vertex; the interior quarters extend the box to the diameter on both axes.
        await AssertTolerance(ring, Math.Sqrt(128) * 1e-7 * 10, 1e-6);
        await Assert.That(ring.ReadPlanarEdges([new(0)], default).Tolerance!.Value).IsEqualTo(1e-6);

        // The rational form uses a unit parameter interval; the circle label's parameter is an angle.
        var halfRingForm = new CircularArc3d(circle, 0, Math.PI).ToBSplineCurve();
        var labeled = new Brep([new(halfRingForm.Evaluate(0)), new(halfRingForm.Evaluate(1))],
            [new BrepEdge(halfRingForm, new(0, 1), new(0), new(1)) { CurveLabel = circle }], [], [],
            [new(new(0), [], [new(0)])], [new(true, [new(0)])]);
        await AssertTolerance(labeled, Math.Sqrt(80) * 1e-7 * 10, 8e-6);

        // x = t, y = 4t(1-t). On [.25,.75] the three quarter samples include the point (.5,1),
        // while the two topological endpoints lie at y=.75. The untrimmed control point has y=2.
        var spline = new BSplineCurve(2, [default, new(.5, 2, 0), new(1, 0, 0)], [0, 0, 0, 1, 1, 1]);
        var trimmed = new Brep([new(spline.Evaluate(.25)), new(spline.Evaluate(.75))],
            [new(spline, new(.25, .75), new(0), new(1))], [], [], [new(new(0), [], [new(0)])], [new(true, [new(0)])]);
        await AssertTolerance(trimmed, Math.Sqrt(.3125) * 1e-7 * 10, 1e-6);
    }

    [Test]
    public async Task Standalone_tolerance_should_include_isolated_vertices_and_fallback_for_empty_or_degenerate_bodies()
    {
        var line = new LineSegment3d(default, new(1, 0, 0));
        var mixed = new Brep([new(line.Start), new(line.End), new(new(0, 6, 0))],
            [new(line, new(0, 1), new(0), new(1))], [], [], [new(new(0), [], [new(0)]), new(new(0), [], [], new(2))],
            [new(true, [new(0), new(1)])]);
        await AssertTolerance(mixed, Math.Sqrt(37) * 1e-7 * 10, 1e-6);

        var points = new Brep([new(default), new(new(3, 4, 0))], [], [], [],
            [new(new(0), [], [], new(0)), new(new(0), [], [], new(1))], [new(true, [new(0), new(1)])]);
        await AssertTolerance(points, 5 * 1e-7 * 10);

        var point = new Brep([new(new(3, 4, 5))], [], [], [], [new(new(0), [], [], new(0))], [new(true, [new(0)])]);
        await AssertTolerance(point, 1e-6);
        await AssertTolerance(new Brep([], [], [], [], [], []), 1e-6);
    }

    private static async Task AssertTolerance(Brep body, double expected, double? batchTolerance = null)
    {
        var tolerance = body.GetPlanarEdgesTolerance();
        await Assert.That(Math.Abs(tolerance - expected)).IsLessThan(1e-15);
        var record = BrepConverter.ToRecord(body);
        await Assert.That(BrepOperations.GetPlanarEdgesTolerance(record)).IsEqualTo(tolerance);
        var kernelRead = body.ReadPlanarEdges([], default);
        var portableRead = BrepOperations.ReadPlanarEdges(record, [], XY);
        // Portable prism readback also exposes its own endpoint-based kernel tolerance.
        if (batchTolerance is null)
        {
            await Assert.That(kernelRead.Tolerance).IsNull();
            await Assert.That(portableRead.Tolerance).IsNull();
        }
        else
        {
            await Assert.That(kernelRead.Tolerance!.Value).IsEqualTo(batchTolerance.Value).Within(1e-15);
            await Assert.That(portableRead.Tolerance!.Value).IsEqualTo(batchTolerance.Value).Within(1e-15);
        }
    }

    private static BrepEdgeId FindEdge(BrepRecord body, Func<Coordinate3, Coordinate3, bool> predicate)
    {
        for (var i = 0; i < body.Edges.Length; i++)
        {
            var edge = body.Edges[i];
            if (predicate(body.Vertices[edge.StartVertex!.Value].Point, body.Vertices[edge.EndVertex!.Value].Point))
                return new(i);
        }
        throw new InvalidOperationException("The test body is missing an expected edge.");
    }

    private static (ICurve3d Curve, ParameterInterval Interval) CurveInput(string fixture)
    {
        var profile = fixture switch
        {
            "line" => (PlanarProfileSegment)new ProfileLine(new(-2, 1), new(4, 3)),
            "circle" => new ProfileArc(new(2, 3), 4, .37, Math.Tau),
            "arc" => new ProfileArc(new(-2, 3), 2, .1, -Math.PI / 3),
            _ => null,
        };
        if (profile is not null)
        {
            var placed = PlanarProfilePlacement.LiftForTopology(profile, default, 4);
            return (placed.Curve, placed.Interval);
        }
        if (fixture == "low-weight")
        {
            var low = new BSplineCurve(2, [new(0, 0, 4), new(1, 3, 4), new(3, 1, 4)], [0, 0, 0, 1, 1, 1], [1, 1e-13, 1]);
            return (low, new(0, 1));
        }
        Point2d[] xy = [default, new(.5, 1), new(1, 1.25), new(2, .5), new(3, 1), new(3.5, .7), new(4, 0)];
        var tilted = fixture.StartsWith("tilted", StringComparison.Ordinal);
        var controls = xy.Select(p => new Point3d(p.X, p.Y, tilted ? 4 + .6 * p.Y : 4)).ToArray();
        var spline = new BSplineCurve(3, controls, [2, 2, 2, 2, 3, 3, 3, 5, 5, 5, 5], [2, 1.5, 2.4, 1.2, 1.8, 1.6, 2]);
        return (spline, new(2.24, 4.8));
    }

    private static Coordinate2[] FitInput(string name)
    {
        if (name == "empty")
            return [];
        if (name == "clamped-join")
            return [default, new(2, 0), new(1, 0), new(1, 3), new(0, 3)];
        if (name.StartsWith("square", StringComparison.Ordinal) || name == "joined-square")
        {
            Coordinate2[] corners = [default, new(10, 0), new(10, 10), new(0, 10)];
            var nodes = new Coordinate2[20];
            for (var i = 0; i < nodes.Length; i++)
            {
                var a = corners[i / 5];
                var b = corners[(i / 5 + 1) % corners.Length];
                var t = (i % 5) / 5d;
                nodes[i] = new(a.X + (b.X - a.X) * t, a.Y + (b.Y - a.Y) * t);
            }
            Coordinate2[] rotated = [.. nodes.AsSpan(2), .. nodes.AsSpan(0, 2)];
            if (name == "square-corner")
                rotated[7] = rotated[7] with { X = rotated[7].X + .001 };
            return rotated;
        }
        var count = name == "hexagon" ? 6 : 16;
        var ring = Enumerable.Range(0, count).Select(i =>
        {
            var angle = name == "uneven-circle" && i != 0 ? .7 + (i - 1) * (Math.Tau - .7) / 15 : i * Math.Tau / count;
            return new Coordinate2(10 * Math.Cos(angle), 10 * Math.Sin(angle));
        }).ToArray();
        if (name == "deviant-node")
            ring[4] = ring[4] with { Y = ring[4].Y + 5e-5 };
        return name switch { "reversed-circle" => [.. ring.Reverse()], "double-winding" => [.. ring, .. ring], _ => ring };
    }

    private static async Task CompareSplineShape(PlanarCurvePieceRecord.Spline piece, ICurve3d original, ParameterInterval interval, bool reversed)
    {
        var weighted = piece.Controls.Select((p, i) =>
        {
            var w = piece.Weights.IsEmpty ? 1 : piece.Weights[i];
            return new HomogeneousPoint2d(new(p.X * w, p.Y * w), w);
        }).ToArray();
        var spline = new HomogeneousBSplineCurve2d(piece.Degree, weighted, piece.Knots.AsSpan());
        await Assert.That(spline.DomainStart).IsEqualTo(reversed ? -interval.Max : interval.Min);
        await Assert.That(spline.DomainEnd).IsEqualTo(reversed ? -interval.Min : interval.Max);
        foreach (var f in new[] { 0d, .23, .6, .88, 1d })
        {
            var t = interval.Evaluate(f);
            var point = Target.DropToPlane(original.Evaluate(t));
            await Assert.That(spline.Evaluate(reversed ? -t : t).DistanceTo(point)).IsLessThan(1e-12);
        }
    }

    private static async Task Compare(string key, IReadOnlyList<double> actual)
    {
        var values = (await CurvatureSampleReference.Read())[key];
        await Assert.That(actual.Count).IsEqualTo(values.Length);
        for (var i = 0; i < values.Length; i++)
            await Assert.That(Math.Abs(actual[i] - values[i])).IsLessThan(3e-11).Because($"observation {i}");
    }
}
