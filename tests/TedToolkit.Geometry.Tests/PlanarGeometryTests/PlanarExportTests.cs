using System.Text.Json;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.PlanarGeometryTests;

internal sealed class PlanarExportTests
{
    private const double QuarterWeight = .707106781186547524400844362104849039;
    private static readonly double Far = Math.ScaleB(1, 52);

    [Test]
    [Arguments("circle")]
    [Arguments("elliptic-loop")]
    [Arguments("cw-arc")]
    [Arguments("mixed-closed")]
    [Arguments("fragmented")]
    [Arguments("long-arc")]
    [Arguments("large-center")]
    [Arguments("grid-arc")]
    [Arguments("grid-line-refusal")]
    [Arguments("phase-refusal")]
    [Arguments("conic-fallback")]
    [Arguments("ellipse-fallback")]
    [Arguments("bezier")]
    [Arguments("closed-polyline")]
    [Arguments("refuse-prefit")]
    [Arguments("bad-input")]
    public async Task Should_prepare_the_same_export_geometry_and_preserve_original_refusal_indices(string name)
    {
        var (pieces, closed, style, encoding) = Path(name);
        List<double> values;
        try
        {
            var shapes = PlanarExportOperations.ConvertPath(pieces, closed, style, encoding);
            var roundTrip = JsonSerializer.Deserialize<PlanarPathShapeRecord[]>(JsonSerializer.Serialize(shapes))!;
            values = [1, roundTrip.Length];
            foreach (var shape in roundTrip)
                Append(values, shape);
        }
        catch (PlanarPathExportException error)
        {
            values = [0, error.PieceIndex ?? -1, error.PieceCount ?? -1];
        }
        await Compare($"path-export-{name}", values);
    }

    [Test]
    [Arguments("circle")]
    [Arguments("ellipse")]
    [Arguments("points")]
    [Arguments("open")]
    [Arguments("closed")]
    [Arguments("diagonal")]
    [Arguments("same-points")]
    [Arguments("duplicate-seam")]
    [Arguments("terminal-bulge")]
    [Arguments("underflow")]
    [Arguments("budget")]
    [Arguments("overturn")]
    public async Task Should_enclose_full_finite_supports_and_respect_bulge_admission(string name)
    {
        bool success;
        PlanarExportBoundsRecord bounds;
        switch (name)
        {
            case "circle":
                success = PlanarExportOperations.TryGetCircleBounds(new(1e12, -2), .25, out bounds);
                break;
            case "ellipse":
                success = PlanarExportOperations.TryGetEllipseBounds(new(new(3, -2), new(4, 3), .45, -.4, 1.6), out bounds);
                break;
            case "points":
                success = PlanarExportOperations.TryGetPointBounds([new(1e30, -1e30), new(2e30, 5), new(3e30, 2)], out bounds);
                break;
            default:
                var vertices = name switch
                {
                    "closed" or "terminal-bulge" => new[] { Vertex(-1, 0, 1), Vertex(1, 0, -1) },
                    "diagonal" => [Vertex(1, 2, .3), Vertex(4, 9, 0)],
                    "same-points" => [Vertex(1, 2, 0), Vertex(1, 2, 0)],
                    "duplicate-seam" => [Vertex(1, 2, 0), Vertex(3, 4, 0), Vertex(1, 2, 0)],
                    "underflow" => [Vertex(1, 2, 1e-180), Vertex(3, 4, 0)],
                    "overturn" => [Vertex(1, 2, 1.01), Vertex(3, 4, 0)],
                    _ => [Vertex(-1, 0, 1), Vertex(1, 0, 0)],
                };
                var closed = name is "closed" or "duplicate-seam";
                success = name == "budget"
                    ? PlanarExportOperations.TryGetBulgedBounds(vertices, closed, out bounds, maximumVertices: 2, maximumWork: 513)
                    : PlanarExportOperations.TryGetBulgedBounds(vertices, closed, out bounds);
                break;
        }
        await Compare($"export-bounds-{name}", success ? [1, bounds.Min.X, bounds.Min.Y, bounds.Max.X, bounds.Max.Y] : [0],
            exact: true);
    }

    [Test]
    public async Task Should_read_both_bulge_directions_and_directed_extrema()
    {
        var inputs = new[] { (Vertex(-1, 0, 1), new Coordinate2(1, 0)), (Vertex(-1, 0, -1), new Coordinate2(1, 0)),
            (Vertex(2, 5, 0), new Coordinate2(3, 9)) };
        var values = new List<double>();
        foreach (var (from, to) in inputs)
        {
            var points = PlanarExportOperations.GetBulgedEdgePoints(from, to);
            values.Add(points.Length);
            foreach (var point in points)
                values.AddRange([point.X, point.Y]);
            var arc = PlanarExportOperations.ReadBulgedArc(from, to);
            if (arc is null)
                values.Add(0);
            else
                values.AddRange([1, arc.Center.X, arc.Center.Y, arc.Radius, arc.StartAngleRadians, arc.SweepRadians]);
        }
        await Compare("path-export-bulged-extrema", values);
    }

    [Test]
    public async Task Should_keep_fused_transforms_and_writer_scalar_admission()
    {
        await Assert.That(PlanarExportOperations.TryTransformPoint(new(1e308, 1), 2, new(-1e308, -6), out var transformed)).IsTrue();
        await Assert.That(PlanarExportOperations.TryScaleAxis(new(3, -5), 1.5, out var axis)).IsTrue();
        await Assert.That(PlanarExportOperations.TryScaleLength(-2, -3, out var length)).IsTrue();
        await Compare("path-export-transforms",
        [
            transformed.X, transformed.Y, axis.X, axis.Y, length,
            Flag(!PlanarExportOperations.TryScaleLength(1e-308, 1e-308, out _)),
            Flag(PlanarExportOperations.AreArcFieldsFinite(-double.MaxValue, double.MaxValue)),
            Flag(PlanarExportOperations.AreFiniteDegrees(double.MaxValue)),
            Flag(PlanarExportOperations.HasFiniteAxis(new(1e-300, 0))),
            Flag(PlanarExportOperations.HaveDistinctDegrees(20, 380)),
            Flag(PlanarExportOperations.HaveDistinctDegrees(350, 20)),
        ], exact: true);
    }

    [Test]
    public async Task Should_separate_admission_from_encoding_and_preserve_the_original_controls()
    {
        var q = new ProfileConicRecord(new(8, -2), new(8, 0), new(3, 0), QuarterWeight);
        var point = new Coordinate2(0, 0);
        var rejected = new PlanarPathEncoding(length: _ => null);
        PlanarExportOperations.ValidatePiece(new ProfileLineRecord(point, new(4, 0)), 9, 10);
        await Assert.That(() => PlanarExportOperations.ConvertPath([], false, PlanarPathStyle.LinesAndArcs, arcTolerance: 1e-12))
            .Throws<PlanarPathExportException>();
        await Assert.That(() => PlanarExportOperations.ConvertPiece(new ProfileLineRecord(point, point), 9, 10, rejected))
            .Throws<PlanarPathExportException>();
        var fallback = (PlanarPathShapeRecord.Spline)PlanarExportOperations.ConvertPiece(q, 0, 1,
            new(minimumEllipseRatio: .7));
        await Assert.That(fallback.Controls.SequenceEqual([q.Start, q.Apex, q.End])).IsTrue();
        await Assert.That(fallback.Weights.SequenceEqual([1, q.Weight, 1])).IsTrue();
        var circle = Arc(default, 3, 0, Math.Tau);
        var full = PlanarExportOperations.RecognizeLoop(new([circle]));
        await Assert.That(full is PlanarPathShapeRecord.Circle).IsTrue();
    }

    /// <summary>Checks that a piece whose entire support encodes to one point joins its neighbors.</summary>
    [Test]
    [Arguments("line")]
    [Arguments("conic")]
    [Arguments("cubic")]
    [Arguments("bezier")]
    public async Task Should_join_polyline_neighbors_through_a_piece_written_as_one_point(string kind)
    {
        Coordinate2 start = new(0, 0), from = new(1, 0), to = new(1.0002, 0), end = new(1.0002, 1);
        var control = new Coordinate2(1.0001, .0001);
        ProfileSegmentRecord piece = kind switch
        {
            "line" => Line(from, to),
            "conic" => new ProfileConicRecord(from, control, to, .7),
            "cubic" => new ProfileBezierRecord([from, control, new(1.0002, .0001), to]),
            "bezier" => new ProfileBezierRecord([from, control, new(1.0002, .0001), new(1.0003, 0), to]),
            _ => throw new ArgumentOutOfRangeException(nameof(kind)),
        };
        var actual = (PlanarPathShapeRecord.Polyline)PlanarExportOperations.ConvertPath([Line(start, from), piece, Line(to, end)],
            false, PlanarPathStyle.BulgedPolyline, GridEncoding()).Single();
        await Assert.That(actual.Closed).IsFalse();
        await Assert.That(actual.Vertices.SequenceEqual([new(start, 0), new(to, 0), new(end, 0)])).IsTrue();
    }

    /// <summary>Checks that stored closure is retained through pieces collapsed by the writer at the beginning.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_close_through_a_piece_written_as_one_point_at_the_start(bool includeZeroLength)
    {
        Coordinate2 before = new(1, 0), after = new(1.0002, 0), top = new(1.0002, 1), origin = default;
        ProfileSegmentRecord[] closingRun = [Line(after, top), Line(top, origin), Line(origin, before)];
        ProfileSegmentRecord[] path = includeZeroLength
            ? [Line(before, before), Line(before, after), .. closingRun]
            : [Line(before, after), .. closingRun];
        BulgedPathVertexRecord[] expected = includeZeroLength
            ? [new(after, 0), new(after, 0), new(top, 0), new(origin, 0)]
            : [new(after, 0), new(top, 0), new(origin, 0)];
        var actual = (PlanarPathShapeRecord.Polyline)PlanarExportOperations.ConvertPath(path, true,
            PlanarPathStyle.BulgedPolyline, GridEncoding()).Single();
        await Assert.That(actual.Closed).IsTrue();
        await Assert.That(actual.Vertices.SequenceEqual(expected)).IsTrue();
    }

    /// <summary>Checks that a collapsed encoded piece disappears while a literal zero-length line remains open.</summary>
    [Test]
    public async Task Should_keep_literal_zero_length_lines_while_skipping_encoded_slivers()
    {
        var point = new Coordinate2(1, 0);
        var encoding = GridEncoding();
        var absent = PlanarExportOperations.ConvertPath([Line(point, new(1.0002, 0))], false, PlanarPathStyle.BulgedPolyline, encoding);
        await Assert.That(absent.IsEmpty).IsTrue();
        var actual = (PlanarPathShapeRecord.Polyline)PlanarExportOperations.ConvertPath([Line(point, point)], true,
            PlanarPathStyle.BulgedPolyline, encoding).Single();
        await Assert.That(actual.Closed).IsFalse();
        await Assert.That(actual.Vertices.SequenceEqual([new(point, 0), new(point, 0)])).IsTrue();
    }

    /// <summary>Checks that exact mode still refuses the original encoded-collapsed interior line.</summary>
    [Test]
    public async Task Should_report_the_original_refusal_for_a_line_written_as_one_point_in_exact_mode()
    {
        Coordinate2 from = new(1, 0), to = new(1.0002, 0);
        PlanarPathExportException? refusal = null;
        try
        {
            _ = PlanarExportOperations.ConvertPath([Line(default, from), Line(from, to), Line(to, new(1.0002, 1))],
                false, PlanarPathStyle.Exact, GridEncoding());
        }
        catch (PlanarPathExportException error)
        {
            refusal = error;
        }
        await Assert.That(refusal?.PieceIndex ?? -1).IsEqualTo(1);
        await Assert.That(refusal?.PieceCount ?? -1).IsEqualTo(3);
    }

    /// <summary>Checks that chained conic slivers move the trailing zero-length lines but preserve the preceding edge.</summary>
    [Test]
    public async Task Should_move_only_the_trailing_zero_length_vertices_to_the_last_collapsed_endpoint()
    {
        Coordinate2 start = default, first = new(1, 0), middle = new(1.0002, 0), last = new(1.0003, 0), end = new(1, 2);
        var a = new ProfileConicRecord(first, new(1.0001, .0001), middle, .7);
        var b = new ProfileConicRecord(middle, new(1.00025, -.0001), last, .7);
        var actual = (PlanarPathShapeRecord.Polyline)PlanarExportOperations.ConvertPath(
            [Line(start, first), Line(first, first), Line(first, first), a, b, Line(last, end)], false,
            PlanarPathStyle.BulgedPolyline, GridEncoding()).Single();
        await Assert.That(actual.Closed).IsFalse();
        await Assert.That(actual.Vertices.SequenceEqual([new(start, 0), new(last, 0), new(last, 0), new(last, 0), new(end, 0)])).IsTrue();
    }

    /// <summary>Checks that circular arcs and Béziers with encoded interior extent remain entities.</summary>
    [Test]
    public async Task Should_keep_curves_whose_equal_encoded_endpoints_do_not_represent_the_complete_support()
    {
        var arc = Arc(default, 1, 0, .0001);
        var bezier = new ProfileBezierRecord([new(1, 0), new(1.0012, .0003), new(1.0002, 0)]);
        var encoding = GridEncoding();
        var shapes = PlanarExportOperations.ConvertPath([arc, bezier], false, PlanarPathStyle.BulgedPolyline, encoding);
        await Assert.That(shapes.Length).IsEqualTo(2);
        await Assert.That(shapes[0] is PlanarPathShapeRecord.Arc).IsTrue();
        await Assert.That(shapes[1] is PlanarPathShapeRecord.Spline).IsTrue();
    }

    /// <summary>Checks that the closing flag cannot duplicate the first encoded vertex.</summary>
    [Test]
    public async Task Should_keep_the_run_open_when_the_last_vertex_would_repeat_the_closing_vertex()
    {
        Coordinate2 a = default, b = new(1, 0), c = new(1, 1);
        var actual = (PlanarPathShapeRecord.Polyline)PlanarExportOperations.ConvertPath(
            [Line(a, b), Line(b, c), Line(c, a), Line(a, a)], true, PlanarPathStyle.BulgedPolyline, GridEncoding()).Single();
        await Assert.That(actual.Closed).IsFalse();
        await Assert.That(actual.Vertices.SequenceEqual([new(a, 0), new(b, 0), new(c, 0), new(a, 0), new(a, 0)])).IsTrue();
    }

    private static PlanarPathEncoding GridEncoding()
    {
        static double? Encode(double value) => Math.Round(value * 1e3, MidpointRounding.AwayFromZero) / 1e3;
        return new(Encode, Encode);
    }

    private static (ProfileSegmentRecord[], bool, PlanarPathStyle, PlanarPathEncoding?) Path(string name)
    {
        var center = new Coordinate2(3, -2);
        var cubic = new ProfileBezierRecord([new(0, 0), new(1, 4), new(5, -1), new(6, 2)]);
        ProfileConicRecord[] ellipse =
        [
            new(new(8, -2), new(8, 0), new(3, 0), QuarterWeight),
            new(new(3, 0), new(-2, 0), new(-2, -2), QuarterWeight),
            new(new(-2, -2), new(-2, -4), new(3, -4), QuarterWeight),
            new(new(3, -4), new(8, -4), new(8, -2), QuarterWeight),
        ];
        return name switch
        {
            "circle" => ([Arc(center, 3, 0, Math.PI), Arc(center, 3, 3 * Math.PI, Math.PI)], true, PlanarPathStyle.BulgedPolyline, null),
            "elliptic-loop" => (ellipse, true, PlanarPathStyle.BulgedPolyline, null),
            "cw-arc" => ([Arc(center, 2, .2, -1.7)], false, PlanarPathStyle.Exact, null),
            "mixed-closed" => ([Line(default, new(1, 0)), cubic, Line(new(6, 2), default)], true, PlanarPathStyle.BulgedPolyline, null),
            "fragmented" => ([Line(default, new(1, 0)), Line(new(1 + 1e-12, 0), new(2, 0))], true, PlanarPathStyle.BulgedPolyline, null),
            "long-arc" => ([Arc(default, 5, 0, -1.5 * Math.PI)], false, PlanarPathStyle.BulgedPolyline, null),
            "large-center" => ([Arc(new(Far, Far), .75, 0, Math.PI / 2)], false, PlanarPathStyle.BulgedPolyline, null),
            "grid-arc" => ([Arc(default, 1, 0, .001)], false, PlanarPathStyle.BulgedPolyline, new(Grid, Grid)),
            "grid-line-refusal" => ([Line(default, new(1, 0)), Line(default, new(11, 0))], false, PlanarPathStyle.Exact,
                new(length: v => v <= 10 ? v : null)),
            "phase-refusal" => ([Arc(default, 1, 1e12, .7)], false, PlanarPathStyle.Exact, null),
            "conic-fallback" => ([new ProfileConicRecord(new(Far + 4, 0), new(Far + 4, 2), new(Far + 1, 2), QuarterWeight)],
                false, PlanarPathStyle.Exact, null),
            "ellipse-fallback" => ([ellipse[0]], false, PlanarPathStyle.Exact, new(minimumEllipseRatio: .5)),
            "closed-polyline" => ([Line(default, new(2, 0)), Line(new(2, 0), new(2, 3)), Line(new(2, 3), default)],
                true, PlanarPathStyle.BulgedPolyline, null),
            "refuse-prefit" => ([cubic], false, PlanarPathStyle.LinesAndArcs, null),
            "bad-input" => ([Line(default, new(1, 0)), Arc(default, 2, 0, Math.Tau + 1e-6)], false, PlanarPathStyle.Exact, null),
            _ => ([cubic], false, PlanarPathStyle.Exact, null),
        };
    }

    private static void Append(List<double> values, PlanarPathShapeRecord shape)
    {
        switch (shape)
        {
            case PlanarPathShapeRecord.Line x:
                values.AddRange([0, x.Start.X, x.Start.Y, x.End.X, x.End.Y]);
                break;
            case PlanarPathShapeRecord.Circle x:
                values.AddRange([1, x.Center.X, x.Center.Y, x.Radius]);
                break;
            case PlanarPathShapeRecord.Arc x:
                values.AddRange([2, x.Center.X, x.Center.Y, x.Radius, x.StartDegrees, x.EndDegrees]);
                break;
            case PlanarPathShapeRecord.Ellipse x:
                values.AddRange([3, x.Center.X, x.Center.Y, x.MajorSemiAxis.X, x.MajorSemiAxis.Y, x.AxisRatio,
                    x.StartAngleRadians, x.EndAngleRadians]);
                break;
            case PlanarPathShapeRecord.Spline x:
                values.AddRange([4, x.Degree, x.Controls.Length]);
                foreach (var p in x.Controls)
                    values.AddRange([p.X, p.Y]);
                values.AddRange(x.Knots);
                values.Add(x.Weights.Length);
                values.AddRange(x.Weights);
                break;
            case PlanarPathShapeRecord.Polyline x:
                values.AddRange([5, Flag(x.Closed), x.Vertices.Length]);
                foreach (var v in x.Vertices)
                    values.AddRange([v.Point.X, v.Point.Y, v.Bulge]);
                break;
            default:
                throw new InvalidOperationException("Unexpected export shape.");
        }
    }

    private static ProfileLineRecord Line(Coordinate2 a, Coordinate2 b) => new(a, b);
    private static ProfileArcRecord Arc(Coordinate2 c, double r, double start, double sweep) => new(c, r, start, sweep);
    private static BulgedPathVertexRecord Vertex(double x, double y, double bulge) => new(new(x, y), bulge);
    private static double? Grid(double v) => Math.Round(v * 1000, MidpointRounding.AwayFromZero) / 1000;
    private static double Flag(bool value) => value ? 1 : 0;

    private static async Task Compare(string key, IReadOnlyList<double> actual, bool exact = false)
    {
        var expected = (await CurvatureSampleReference.Read())[key];
        await Assert.That(actual.Count).IsEqualTo(expected.Length);
        for (var i = 0; i < expected.Length; i++)
        {
            if (exact)
                await Assert.That(actual[i]).IsEqualTo(expected[i]).Because($"observation {i}");
            else
                await Assert.That(Math.Abs(actual[i] - expected[i])).IsLessThan(2e-12).Because($"observation {i}");
        }
    }
}
