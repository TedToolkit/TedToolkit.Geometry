using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using Piece = TedToolkit.Geometry.PlanarCurvePiece;

namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed class PlanarOutlineTests
{
    [Test]
    public async Task Should_simplify_circular_and_flat_conics_for_a_silhouette()
    {
        var quarters = Enumerable.Range(0, 4).Select(i => Quarter(i * Math.PI / 2)).ToArray();
        var expected = await ReadSolidCore();
        var round = Tidy(quarters);
        await Compare(round, expected["outline-round"]);
        await Compare(Tidy([quarters[0]]), expected["outline-as-arc"]);
        await Compare(Tidy(quarters.Reverse().ToArray()), expected["outline-backwards"]);
        await Compare(Tidy([Arc(0, 1e-10)]), expected["outline-tiny"]);
        var straight = Tidy([FlatConic(), new Piece.Point(new(15, 30))]);
        await Compare(straight, expected["outline-flat-and-point"]);
        await Assert.That(round.Single()).IsTypeOf<Piece.Circle>();
        var line = (ProfileLine)((Piece.Segment)straight[0]).Geometry;
        await Assert.That(line.End.X).IsGreaterThan(2);

        static Piece[] Tidy(Piece[] pieces) =>
            PlanarOutlineOperations.TidySilhouette(ToRecord(pieces)).Select(PlanarProfileConverter.ToKernel).ToArray();
    }

    [Test]
    public async Task Should_split_double_knot_spans_with_normalized_endpoint_weights_only_for_stretches()
    {
        var weight = Math.Sqrt(.5);
        var spline = new Piece.Spline(2, [0, 0, 0, .4, .4, 1, 1, 1],
            [new(2, 0), new(2, 1), new(0, 1), new(-2, 1), new(-2, 0)], [2, 2 * weight, 2, weight, .5]);
        var smooth = new Piece.Spline(2, [0, 0, 0, .5, 1, 1, 1], [new(0, 0), new(1, 1), new(2, 0), new(3, 1)], [1, 1, 1, 1]);
        var oversized = new Piece.Spline(2, [0, 0, 0, 1, 1, 1], [new(0, 0), new(1, 1), new(2, 0)], [1, 1e8, 1]);
        var expected = await ReadSolidCore();
        var normalized = PlanarOutline.TidyStretch([new Piece.Point(new(15, 30)), spline, smooth, oversized, FlatConic()]);
        await Compare(normalized, expected["outline-stretch"]);
        await Compare(PlanarOutline.TidySilhouette([spline]), expected["outline-silhouette-spline"]);
        var a = (ProfileConic)((Piece.Segment)normalized[0]).Geometry;
        var b = (ProfileConic)((Piece.Segment)normalized[1]).Geometry;
        await Assert.That(a.Weight).IsEqualTo(weight).Within(1e-15);
        await Assert.That(b.Weight).IsEqualTo(weight).Within(1e-15);
        await Assert.That(a.End).IsEqualTo(b.Start);
    }

    [Test]
    public async Task Should_snap_in_traversal_order_and_preserve_closed_splines()
    {
        var open = OpenSpline();
        var periodic = PeriodicSpline();
        Piece[] pieces =
        [
            Line(new(0, 0), new(1, 0)),
            new Piece.Arc(new(1, 1), new(1 + 2e-6, 0), new(2, 1)),
            Conic(new(2 + 2e-6, 1), new(3, 1), new(3, 2)),
            open,
            periodic,
        ];
        var snapped = PlanarOutlineOperations.SnapSharedEndpoints(ToRecord(pieces), 1e-5)
            .Select(PlanarProfileConverter.ToKernel).ToArray();
        await Compare(snapped, (await ReadSolidCore())["outline-snap"]);
        await Assert.That(((Piece.Spline)snapped[3]).Controls[0]).IsEqualTo(new(3, 2));
        await Assert.That(((Piece.Spline)snapped[4]).Controls[0]).IsEqualTo(periodic.Controls[0]);
        await Assert.That(open.Controls[0]).IsEqualTo(new(3, 2 + 2e-6));

        var firstMatch = PlanarOutline.SnapSharedEndpoints([Line(new(0, 0), new(.15, 0)),
            Line(new(.075, 0), new(1, 1))], .1);
        await Assert.That(((Piece.Segment)firstMatch[1]).Geometry.Start).IsEqualTo(default(Point2d));
    }

    [Test]
    public async Task Should_merge_collinear_intervals_and_only_geometrically_matching_other_pieces()
    {
        var circle = new Piece.Circle(new(5, 5), 1);
        var ellipse = new Piece.Ellipse(new(1, 2), new(1, 6), 1);
        var conic = Conic(new(2 + 2e-6, 1), new(3, 1), new(3, 2));
        var open = OpenSpline();
        var point = new Piece.Point(new(15, 30));
        Piece[] input =
        [
            circle, Line(new(2, 0), new(0, 0)), Line(new(3, 0), new(1, 0)),
            Line(new(7, 0), new(8, 0)), Line(new(0, 1), new(1, 1)), circle,
            ellipse, ellipse with { MajorEnd = new(1, -2) }, conic,
            new Piece.Segment(conic.Geometry.Reverse()), open, open with { Controls = [.. open.Controls.Reverse()] },
            PeriodicSpline(), point, point,
        ];
        var expected = await ReadSolidCore();
        var merged = PlanarOutlineOperations.MergeCoincident(ToRecord(input), 1e-8)
            .Select(PlanarProfileConverter.ToKernel).ToArray();
        await Compare(merged, expected["outline-coincidence"]);
        await Compare(PlanarOutline.MergeCoincident([Arc(0, 5e-8), Arc(5e-8, 0), Arc(0, 5e-8)], 1e-7), expected["outline-arcs"]);

        var weights = new Piece.Spline(2, [0, 0, 0, 1, 1, 1], open.Controls, [1, .7, 1]);
        await Assert.That(PlanarOutline.MergeCoincident([weights, weights with { Controls = [.. weights.Controls.Reverse()] }],
            1e-8).Length).IsEqualTo(2);
    }

    [Test]
    public async Task Should_match_analytic_and_sampled_point_nearness()
    {
        var circle = new Piece.Circle(new(5, 5), 1);
        var line = Line(default, new(4, 0));
        var arc = Arc(0, Math.PI / 2);
        var conic = Quarter(0);
        var ellipse = new Piece.Ellipse(new(1, 2), new(1, 6), 1);
        var point = PlanarOutline.EvaluateEllipse(ellipse, .37);
        var w = Math.Sqrt(.5);
        (Piece Geometry, Point2d Point, double Tolerance)[] cases =
        [
            (line, new(2, .00001), 1e-4), (line, new(4.002, 0), 1e-3),
            (circle, new(5, 6), 1e-9), (circle, new(5, 5), 1e-6),
            (arc, new(w, w), 1e-9), (arc, new(-1, 0), 1e-9), (conic, new(w, w), 1e-9), (conic, new(-1, 0), 1e-9),
            (ellipse, point, 1e-9), (ellipse, new(1, 2), 1e-9), (new Piece.Point(new(15, 30)), new(15, 30), 1),
            (OpenSpline(), new(.2, .3), 1),
        ];
        var expected = await ReadSolidCore();
        var near = cases.Select(input => PlanarOutlineOperations.IsNear(PlanarProfileConverter.ToRecord(input.Geometry),
            new(input.Point.X, input.Point.Y), input.Tolerance) ? 1d : 0d).ToArray();
        await Assert.That(near.SequenceEqual(expected["outline-near"])).IsTrue();
        await Assert.That(point.DistanceTo(new(expected["outline-ellipse-evaluate"][0], expected["outline-ellipse-evaluate"][1])))
            .IsLessThan(1e-13);
        await Assert.That(() => PlanarOutline.IsNear(line, default, -1)).Throws<ArgumentOutOfRangeException>();
    }

    [Test]
    public async Task Should_round_trip_specialized_outlines_and_default_older_spline_records()
    {
        PlanarCurvePieceRecord[] shapes =
        [
            new PlanarCurvePieceRecord.Point(new(2, 3)),
            new PlanarCurvePieceRecord.Arc(new(0, 0), new(1 + 1e-6, 0), new(0, 1)),
            new PlanarCurvePieceRecord.Ellipse(new(1, 2), new(1, 6), 1),
            new PlanarCurvePieceRecord.Circle(new(1, 2), 3),
            new PlanarCurvePieceRecord.Spline(2, [], [new(0, 0), new(1, 0), new(2, 1)], []) { UsesFitPoints = true, IsPeriodic = true },
        ];
        var json = JsonSerializer.Serialize(shapes, JsonSerializerOptions.Web);
        var read = JsonSerializer.Deserialize<PlanarCurvePieceRecord[]>(json, JsonSerializerOptions.Web)!;
        for (var i = 0; i < shapes.Length; i++)
        {
            var back = PlanarProfileConverter.ToRecord(PlanarProfileConverter.ToKernel(read[i]));
            await Assert.That(JsonSerializer.Serialize(back, JsonSerializerOptions.Web))
                .IsEqualTo(JsonSerializer.Serialize(shapes[i], JsonSerializerOptions.Web));
        }
        PlanarCurvePieceRecord legacy = new PlanarCurvePieceRecord.Spline(2, [0, 0, 0, 1, 1, 1],
            [new(0, 0), new(1, 1), new(2, 0)], [1, .7, 1]);
        var oldJson = JsonSerializer.Serialize(legacy, JsonSerializerOptions.Web);
        await Assert.That(oldJson.Contains("usesFitPoints", StringComparison.Ordinal)).IsFalse();
        await Assert.That(oldJson.Contains("isPeriodic", StringComparison.Ordinal)).IsFalse();
        var kernel = (Piece.Spline)PlanarProfileConverter.ToKernel(JsonSerializer.Deserialize<PlanarCurvePieceRecord>(oldJson,
            JsonSerializerOptions.Web)!);
        await Assert.That(kernel.UsesFitPoints || kernel.IsPeriodic).IsFalse();
        var implicitParameters = JsonSerializer.Deserialize<PlanarCurvePieceRecord>(
            """{"$type":"spline","degree":2,"controls":[{"x":0,"y":0},{"x":1,"y":1},{"x":2,"y":0}]}""",
            JsonSerializerOptions.Web)!;
        var normalized = (PlanarCurvePieceRecord.Spline)PlanarProfileConverter.ToRecord(
            PlanarProfileConverter.ToKernel(implicitParameters));
        await Assert.That(normalized.Knots.IsEmpty && normalized.Weights.IsEmpty).IsTrue();
    }

    private static async Task Compare(IReadOnlyCollection<Piece> pieces, double[] expected)
    {
        var data = new List<double> { pieces.Count };
        foreach (var piece in pieces)
            switch (piece)
            {
                case Piece.Point p:
                    data.Add(0);
                    Point(p.Position);
                    break;
                case Piece.Segment { Geometry: ProfileLine line }:
                    data.Add(1);
                    Point(line.Start);
                    Point(line.End);
                    break;
                case Piece.Circle circle:
                    data.Add(2);
                    Point(circle.Center);
                    data.Add(circle.Radius);
                    break;
                case Piece.Arc arc:
                    data.Add(3);
                    Point(arc.Center);
                    Point(arc.Start);
                    Point(arc.End);
                    break;
                case Piece.Segment { Geometry: ProfileConic conic }:
                    data.Add(4);
                    Point(conic.Start);
                    Point(conic.Apex);
                    Point(conic.End);
                    data.Add(conic.Weight / (1 + conic.Weight));
                    break;
                case Piece.Ellipse ellipse:
                    data.Add(5);
                    Point(ellipse.Center);
                    Point(ellipse.MajorEnd);
                    data.Add(ellipse.MinorRadius);
                    break;
                case Piece.Spline spline:
                    data.AddRange([6, spline.Degree, spline.UsesFitPoints ? 0 : 1, spline.IsPeriodic ? 1 : 0, spline.Controls.Length]);
                    foreach (var point in spline.Controls)
                        Point(point);
                    data.AddRange([spline.Knots.Length, spline.Weights.Length]);
                    data.AddRange(spline.Knots);
                    data.AddRange(spline.Weights);
                    break;
                default:
                    throw new InvalidOperationException();
            }
        await Assert.That(data.Count).IsEqualTo(expected.Length);
        for (var i = 0; i < data.Count; i++)
            await Assert.That(data[i]).IsEqualTo(expected[i]).Within(1e-11 * (1 + Math.Abs(expected[i]))).Because($"entry {i}");

        void Point(Point2d p) => data.AddRange([p.X, p.Y]);
    }

    private static Piece.Spline OpenSpline() =>
        new(2, [], [new(3, 2 + 2e-6), new(.2, .3), new(1e-6, 0)], []) { UsesFitPoints = true };

    private static Piece.Spline PeriodicSpline() =>
        OpenSpline() with { IsPeriodic = true, UsesFitPoints = false };

    private static Piece.Segment Quarter(double start)
    {
        var apex = At(start + Math.PI / 4);
        var w = Math.Sqrt(.5);
        return new(new ProfileConic(At(start), new(apex.X / w, apex.Y / w), At(start + Math.PI / 2), w));
    }

    private static Point2d At(double angle) => new(Math.Cos(angle), Math.Sin(angle));
    private static Piece.Arc Arc(double start, double end) => new(default, At(start), At(end));
    private static Piece.Segment Line(Point2d start, Point2d end) => new(new ProfileLine(start, end));
    private static Piece.Segment FlatConic() => Conic(default, new(4, 0), new(2, 0));
    private static Piece.Segment Conic(Point2d a, Point2d apex, Point2d b) => new(new ProfileConic(a, apex, b, .4 / .6));

    private static PlanarCurvePieceRecord[] ToRecord(Piece[] pieces) => [.. pieces.Select(PlanarProfileConverter.ToRecord)];
    private static Task<IReadOnlyDictionary<string, double[]>> ReadSolidCore() =>
        SolidCoreReference.ReadObservations("geometric_queries", "TEDTOOLKIT_GEOMETRIC_QUERIES_REFERENCE");
}
