using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.PlanarProfileOperationsTests;

internal sealed class PlanarSheetReadbackTests
{
    private static readonly FrameRecord XY = new(default, new(1, 0, 0), new(0, 1, 0));

    [Test]
    [Arguments("disc")]
    [Arguments("disc-below")]
    [Arguments("holes")]
    [Arguments("separate")]
    public async Task Should_read_portable_sheet_regions_in_canonical_order(string name)
    {
        var (sheet, frame) = name switch
        {
            "disc" => (Disc(), XY),
            "disc-below" => (Disc(), new FrameRecord(new(1, 1, 11), new(1, 0, 0), new(0, -1, 0))),
            "holes" => (Sheet(false, [Rectangle(0, 0, 24, 20), Circle(17, 7, 2), Circle(7, 11, 3)]), XY),
            _ => (Sheet(false, [Rectangle(5, 3, 8, 5)], [Rectangle(-3, -2, -1, 2)]), XY),
        };
        var record = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(BrepConverter.ToRecord(sheet)))!;
        var read = PlanarProfileOperations.ReadSheetProfiles(record, frame);
        var values = new List<double> { read.Touching ? 1 : 0, read.Regions.Length };
        foreach (var portable in read.Regions)
        {
            var region = PlanarProfileConverter.ToKernel(portable);
            values.Add(region.Holes.Length);
            var outer = region.Outer.GetSignedArea();
            await Assert.That(outer.Value).IsGreaterThan(outer.ErrorBound);
            await AppendLoop(values, region.Outer);
            foreach (var hole in region.Holes)
            {
                var area = hole.GetSignedArea();
                await Assert.That(area.Value).IsLessThan(-area.ErrorBound);
                await AppendLoop(values, hole);
            }
        }
        await Compare(values, $"sheet-read-{name}");
    }

    [Test]
    [Arguments("spline-reversed")]
    [Arguments("conic-trim")]
    [Arguments("rational-cubic-refused")]
    [Arguments("retrace-refused")]
    [Arguments("off-plane-refused")]
    [Arguments("endpoint-refused")]
    public async Task Should_read_only_certified_curve_images_over_the_active_interval(string name)
    {
        var spline = name switch
        {
            "conic-trim" => Bezier([new(0, 0, 2), new(1, 3, 2), new(4, 1, 2)], [1, .8, 1]),
            "rational-cubic-refused" => Bezier([new(0, 0, 2), new(1, 2, 2), new(2, 1, 2), new(4, 0, 2)], [1, .35, 2, 1]),
            "retrace-refused" => Bezier([new(0, 0, 2), new(5, 0, 2), new(-5, 0, 2), new(2, 0, 2)], []),
            "off-plane-refused" => Bezier([new(0, 0, 2), new(1, 3, 2.01), new(4, 1, 2)], [1, .8, 1]),
            _ => new BSplineCurve(3, [new(0, 0, 2), new(.5, 1, 2), new(1, 1.25, 2), new(2, .5, 2),
                new(3, 1, 2), new(3.5, .7, 2), new(4, 0, 2)], [0, 0, 0, 0, .5, .5, .5, 1, 1, 1, 1]),
        };
        var reversed = name is "spline-reversed" or "endpoint-refused";
        var domain = name switch
        {
            "conic-trim" => new ParameterInterval(.19, .73),
            _ when reversed => new(.12, .89),
            _ => new(0, 1),
        };
        var a = spline.Evaluate(reversed ? domain.Max : domain.Min);
        var b = spline.Evaluate(reversed ? domain.Min : domain.Max);
        if (name == "endpoint-refused")
            a = a.Along(new(1, 0, 0), .001);
        var source = new BrepEdge(spline, domain, new(0), new(1));
        var reader = new PlanarProfileEdgeReader(Frame3d.Identity, Brep.DefaultTolerance);
        var reference = (await CurvatureSampleReference.Read())[$"sheet-edge-{name}"];
        if (reference[0] == 0)
        {
            await Assert.That(() => reader.Read(source, reversed, a, b, 1e-7)).Throws<NotSupportedException>();
            return;
        }
        var actual = new List<double> { 1 };
        AppendSegments(actual, reader.Read(source, reversed, a, b, 1e-7));
        await Compare(actual, reference);
    }

    [Test]
    public async Task Should_distinguish_a_shared_vertex_from_coincident_vertices_and_split_a_repeated_use()
    {
        var first = Rectangle(-3, -2, 0, 0);
        var second = Rectangle(0, 0, 2, 2);
        foreach (var merge in new[] { true, false })
        {
            var sheet = Sheet(merge, [first], [second]).ReadPlanarSheetProfiles(default);
            await Assert.That(sheet.Touching).IsEqualTo(merge);
            await Assert.That(sheet.Regions.Length).IsEqualTo(2);
        }
        PlanarProfileSegment[] repeated = [.. second, .. first.Skip(2), .. first.Take(2)];
        var split = Sheet(true, [repeated]).ReadPlanarSheetProfiles(default);
        await Assert.That(split.Touching).IsFalse();
        await Assert.That(split.Regions.Select(region => region.Outer.GetSignedArea().Value).ToArray()).IsEquivalentTo([6d, 4d]);
    }

    [Test]
    public async Task Should_refuse_a_tilted_frame_and_honor_cancellation_and_reading_tolerance()
    {
        var tilted = new FrameRecord(default, new(1, 0, 0), new(0, .8, .6));
        var expected = (await CurvatureSampleReference.Read())["sheet-read-refusal-tilted"];
        await Assert.That(expected[0]).IsEqualTo(1);
        var disc = Disc();
        await Assert.That(() => disc.ReadPlanarSheetProfiles(FrameConverter.ToKernel(tilted))).Throws<NotSupportedException>();
        await Assert.That(() => disc.ReadPlanarSheetProfiles(default, 0)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => disc.ReadPlanarSheetProfiles(default, cancellationToken: new(true))).Throws<OperationCanceledException>();

        var source = Sheet(false, [Rectangle(0, 0, 2, 2)]);
        var edges = source.Edges.ToArray();
        var edge = edges[0];
        var line = (LineSegment3d)edge.Curve;
        edges[0] = edge with { Curve = new LineSegment3d(line.Start.Along(new(1, 0, 0), 2e-7), line.End) };
        Brep Body() => new(source.Vertices.ToArray(), edges.ToArray(), source.Loops.ToArray(), source.Faces.ToArray(),
            source.Shells.ToArray(), source.Regions.ToArray());
        await Assert.That(() => Body().ReadPlanarSheetProfiles(default)).Throws<NotSupportedException>();
        edges[0] = edges[0] with { Tolerance = 4e-7 };
        await Assert.That(Body().ReadPlanarSheetProfiles(default).Regions.Length).IsEqualTo(1);
    }

    private static Brep Disc() => BrepPrimitives.CreatePlanarCircle(
        FrameConverter.ToKernel(new FrameRecord(new(3, -2, 5), XY.XAxis, XY.YAxis)), 4);

    private static PlanarProfileSegment[] Circle(double x, double y, double radius) => [new ProfileArc(new(x, y), radius, 0, -Math.Tau)];

    private static PlanarProfileSegment[] Rectangle(double x0, double y0, double x1, double y1)
    {
        Point2d[] corners = [new(x0, y0), new(x1, y0), new(x1, y1), new(x0, y1)];
        return Enumerable.Range(0, corners.Length).Select(i => (PlanarProfileSegment)new ProfileLine(corners[i], corners[(i + 1) % 4])).ToArray();
    }

    private static BSplineCurve Bezier(Point3d[] points, double[] weights) =>
        new(points.Length - 1, points, BernsteinPolynomial.UnitKnots(points.Length), weights);

    private static Brep Sheet(bool mergeAcrossFaces, params PlanarProfileSegment[][][] boundaries)
    {
        var vertices = new List<BrepVertex>();
        var edges = new List<BrepEdge>();
        var loops = new List<BrepLoop>();
        var faces = new List<BrepFace>();
        var ids = new Dictionary<Point2d, BrepVertexId>();
        var plane = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        foreach (var face in boundaries)
        {
            if (!mergeAcrossFaces)
                ids.Clear();
            var faceLoops = new List<BrepLoopId>();
            foreach (var loop in face)
            {
                var trims = new BrepEdgeUse[loop.Length];
                for (var i = 0; i < loop.Length; i++)
                {
                    var piece = loop[i];
                    var a = Vertex(piece.Start);
                    var b = Vertex(loop[(i + 1) % loop.Length].Start);
                    var reversed = piece is ProfileLine && i % 2 != 0;
                    var placed = PlanarProfilePlacement.LiftForTopology(reversed ? piece.Reverse() : piece, default, 0);
                    trims[i] = new(new(edges.Count), reversed, placed.Curve);
                    edges.Add(new(placed.Curve, placed.Interval, reversed ? b : a, reversed ? a : b));
                }
                faceLoops.Add(new(loops.Count));
                loops.Add(new(trims));
            }
            faces.Add(new(plane, new(-8, -8, 28, 25), [.. faceLoops]));
        }
        return new([.. vertices], [.. edges], [.. loops], [.. faces],
            [new(new(0), [.. faces.SelectMany((_, i) => new BrepFaceUse[] { new(new(i), false), new(new(i), true) })])],
            [new(true, [new(0)])]);

        BrepVertexId Vertex(Point2d p)
        {
            if (ids.TryGetValue(p, out var id))
                return id;
            id = new(vertices.Count);
            ids.Add(p, id);
            vertices.Add(new(new(p.X, p.Y, 0)));
            return id;
        }
    }

    private static async Task AppendLoop(List<double> values, PlanarProfileLoop loop)
    {
        await Assert.That(loop.IsClosed(1e-7)).IsTrue();
        values.Add(loop.GetSignedArea().Value);
        AppendSegments(values, loop.Segments);
    }

    private static void AppendSegments(List<double> values, IReadOnlyList<PlanarProfileSegment> segments)
    {
        values.Add(segments.Count);
        foreach (var segment in segments)
        {
            values.Add(segment switch { ProfileLine => 0, ProfileArc => 1, ProfileConic => 2, _ => 3 });
            foreach (var t in new[] { 0d, .27, .61, 1 })
            {
                var p = segment.Evaluate(t);
                values.AddRange([p.X, p.Y]);
            }
            if (segment is ProfileArc arc)
                values.AddRange([arc.StartAngleRadians > -Math.PI && arc.StartAngleRadians <= Math.PI ? 1 : 0, arc.SweepRadians]);
            else if (segment is ProfileConic conic)
                values.Add(conic.Weight);
        }
    }

    private static async Task Compare(List<double> actual, string name) => await Compare(actual, (await CurvatureSampleReference.Read())[name]);

    private static async Task Compare(List<double> actual, double[] expected)
    {
        await Assert.That(actual.Count).IsEqualTo(expected.Length);
        for (var i = 0; i < actual.Count; i++)
            await Assert.That(Math.Abs(actual[i] - expected[i])).IsLessThan(2e-9).Because($"observation index {i}");
    }
}
