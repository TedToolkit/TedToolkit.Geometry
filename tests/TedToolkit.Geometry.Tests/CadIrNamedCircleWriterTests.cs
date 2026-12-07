using System.Collections.Immutable;
using System.Text.Json;
using System.Text.Json.Nodes;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.CadIr;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class CadIrNamedCircleWriterTests
{
    private const string Prefix = "toolkit:named-circle";
    private const string ArcEdge = Prefix + ":edge#0";

    [Test]
    [Arguments(1, true, false)]
    [Arguments(3, false, true)]
    [Arguments(4, false, false)]
    public async Task Should_write_the_named_circle_in_its_forward_geometric_range(int quarters, bool clipped, bool nonuniform)
    {
        // The forward quarter and closed winding are source cases from solidcore-cadir write/tests.rs.
        // The 270-degree fixture uses the native uneven spans and scaled last two weights.
        var record = CreateSector(quarters, clipped: clipped, nonuniform: nonuniform);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var unnamed = Parse(CadIrGeometryWriter.WriteBody(WithoutCircleLabel(record), Prefix));
        var output = CadIrGeometryWriter.WriteBody(record, Prefix);
        var written = Parse(output);
        var carrier = Find(written, "edges", ArcEdge)["carrier"]!;
        var geometry = Find(written, "curves", carrier["curve"]!.GetValue<string>())["geometry"]!;
        var sweep = quarters * Math.PI / 2;
        await Assert.That(geometry["kind"]!.GetValue<string>()).IsEqualTo("circle");
        await Assert.That(geometry["radius"]!.GetValue<double>()).IsEqualTo(10);
        await Assert.That(carrier["param_range"]![0]!.GetValue<double>()).IsEqualTo(0).Within(1e-13);
        await Assert.That(carrier["param_range"]![1]!.GetValue<double>()).IsEqualTo(sweep).Within(1e-13);
        await CheckArcPcurves(unnamed, written, record.Edges[0], expectedOccurrences: 1);

        var region = await ReadStrict(output);
        var restored = region.Edges.Single(edge => edge.Curve is CircleRecord);
        var restoredCircle = (CircleRecord)restored.Curve;
        await Assert.That(restoredCircle.Center).IsEqualTo(default(Coordinate3));
        await Assert.That(restoredCircle.XAxis).IsEqualTo(new Coordinate3(1, 0, 0));
        await Assert.That(restoredCircle.YAxis).IsEqualTo(new Coordinate3(0, 1, 0));
        await Assert.That(restored.Start).IsEqualTo(0).Within(1e-13);
        await Assert.That(restored.End).IsEqualTo(sweep).Within(1e-13);
        await Assert.That(restored.StartVertex == restored.EndVertex).IsEqualTo(quarters == 4);
        if (quarters == 4)
            await CheckFullDiskFit(region);
        else
            await Assert.That(BrepOperations.Measure(region).SurfaceArea).IsEqualTo(50 * sweep).Within(3e-5);
    }

    [Test]
    public async Task Should_keep_both_directed_raw_pcurves_and_roll_back_if_the_second_use_loses_its_stations()
    {
        var record = AttachOuterQuarterFace(CreateSector(1), shiftRawStations: false);
        var unnamed = Parse(CadIrGeometryWriter.WriteBody(WithoutCircleLabel(record), Prefix));
        var output = CadIrGeometryWriter.WriteBody(record, Prefix);
        var written = Parse(output);
        await Assert.That(Find(written, "curves", Prefix + ":curve#0")["geometry"]!["kind"]!.GetValue<string>())
            .IsEqualTo("circle");
        await CheckArcPcurves(unnamed, written, record.Edges[0], expectedOccurrences: 2);
        var region = await ReadStrict(output);
        await Assert.That(region.Faces.Length).IsEqualTo(2);
        await Assert.That(BrepOperations.Measure(region).SurfaceArea).IsEqualTo(400).Within(3e-5);

        // The shifted UV knots still lift exactly after the ordinary writer's normalization.
        // The circle substitution would lose the authored stations of this later coedge.
        var changed = AttachOuterQuarterFace(CreateSector(1), shiftRawStations: true);
        await CheckFallback(changed);
        await ReadStrict(CadIrGeometryWriter.WriteBody(changed, Prefix));
    }

    [Test]
    public async Task Should_keep_the_form_for_an_oppositely_directed_named_circle()
    {
        var record = CreateSector(1);
        var edge = record.Edges[0];
        var label = (CircleRecord)edge.CurveLabel!;
        record = record with { Edges = record.Edges.SetItem(0, edge with { CurveLabel = label with { YAxis = new(0, -1, 0) } }) };
        await CheckFallback(record);
        var region = await ReadStrict(CadIrGeometryWriter.WriteBody(record, Prefix));
        await Assert.That(BrepOperations.Measure(region).SurfaceArea).IsEqualTo(25 * Math.PI).Within(3e-5);
    }

    [Test]
    public async Task Should_keep_the_exact_form_for_a_double_winding_or_a_remote_tiny_circle()
    {
        // The first boundary is intentionally multiply wound. The second control net is the
        // positive-weight tiny circle placed far from the origin used in the native refusal.
        await CheckFallback(CreateSector(8));
        await CheckFallback(CreateSector(1, centerX: 1e11, radius: .001));
    }

    [Test]
    public async Task Should_keep_a_form_with_the_same_endpoints_but_a_different_locus()
    {
        var record = CreateSector(1);
        var edge = record.Edges[0];
        var form = (SplineCurveRecord)edge.Curve;
        form = form with { Controls = form.Controls.SetItem(1, form.Controls[1] with { X = 10.125 }) };
        var loop = record.Loops[0];
        record = record with
        {
            Edges = record.Edges.SetItem(0, edge with { Curve = form }),
            Loops = [loop with { Trims = loop.Trims.SetItem(0, loop.Trims[0] with { ParameterCurve = form }) }],
        };
        await CheckFallback(record);
        await ReadStrict(CadIrGeometryWriter.WriteBody(record, Prefix));
    }

    [Test]
    [Arguments(10d)]
    [Arguments(1e9)]
    public async Task Should_keep_the_planar_form_when_the_reader_ignores_an_oversized_edge_tolerance(double radius)
    {
        var record = CreateSector(1, radius: radius);
        var edge = record.Edges[0];
        var label = (CircleRecord)edge.CurveLabel!;
        var displaced = label with { Center = label.Center with { Z = 2e-6 } };
        record = record with
        {
            Tolerance = 1e-6,
            Edges = record.Edges.SetItem(0, edge with { Tolerance = 1001, CurveLabel = displaced }),
            Faces = [record.Faces[0] with { Tolerance = 1e-6 }],
        };

        await CheckFallback(record);
        await ReadStrict(CadIrGeometryWriter.WriteBody(record, Prefix));
        await CheckReaderRejectsForcedCircle(record, Math.PI / 2);
    }

    [Test]
    public async Task Should_keep_the_rational_form_when_the_angular_uv_fit_exhausts_the_reader_budget()
    {
        var record = CreateSector(4, radius: 1e8) with { Tolerance = 1e-5 };

        await CheckFallback(record);
        var restored = await ReadStrict(CadIrGeometryWriter.WriteBody(record, Prefix));
        await Assert.That(restored.Edges.Single().Curve is SplineCurveRecord or HomogeneousSplineCurveRecord).IsTrue();
        await CheckReaderRejectsForcedCircle(record, Math.Tau);
    }

    private static async Task CheckReaderRejectsForcedCircle(BrepRecord record, double angle)
    {
        var document = JsonNode.Parse(CadIrGeometryWriter.WriteBody(WithoutCircleLabel(record), Prefix))!;
        var model = document["model"]!.AsObject();
        var arc = record.Edges[0];
        var label = (CircleRecord)arc.CurveLabel!;
        var carrier = Find(model, "edges", ArcEdge)["carrier"]!;
        carrier["param_range"] = new JsonArray(0d, angle);
        Find(model, "curves", carrier["curve"]!.GetValue<string>())["geometry"] = new JsonObject
        {
            ["kind"] = "circle", ["center"] = new JsonObject
            {
                ["x"] = label.Center.X, ["y"] = label.Center.Y, ["z"] = label.Center.Z,
            },
            ["axis"] = new JsonObject { ["x"] = 0d, ["y"] = 0d, ["z"] = 1d },
            ["ref_direction"] = new JsonObject { ["x"] = 1d, ["y"] = 0d, ["z"] = 0d },
            ["radius"] = label.Radius,
        };
        // Keep the rational pcurve table in the forced wire. ReadFace still fits to the carrier's angles.
        var forced = CadIrGeometryReader.ReadBodies(JsonSerializer.SerializeToUtf8Bytes(document));
        await Assert.That(forced.Regions.IsEmpty).IsTrue();
        await Assert.That(forced.Failures.Single().Message).Contains("does not lift from its support");
    }

    private static async Task CheckFullDiskFit(BrepRecord record)
    {
        const double radius = 10;
        var fit = record.Tolerance!.Value;
        await Assert.That(fit).IsEqualTo(Brep.DefaultTolerance);
        await Assert.That(record.Faces.Single().Plane).IsEqualTo(new PlaneSurfaceRecord(default, new(1, 0, 0), new(0, 1, 0)));
        var disk = BrepConverter.ToKernel(record, validateTopology: true);
        var face = disk.GetFace(new(0));
        await Assert.That(face.Loops.Length).IsEqualTo(1);
        var trim = disk.GetLoop(face.Loops[0]).GetTrim(0).ParameterCurve;
        var edge = disk.GetEdge(new(0));
        for (var i = 0; i <= 128; i++)
        {
            var angle = edge.Interval.Evaluate(i / 128d);
            await Assert.That(trim.Evaluate(angle).OffsetFrom(edge.Curve.Evaluate(angle)).Length).IsLessThanOrEqualTo(fit);
        }

        var spline = BrepCurveGeometry.ReadExactAffineSpline(trim, edge.Interval) ??
            throw new InvalidOperationException("The fitted disk boundary must have a spline form.");
        var band = BSplineSurface.CreateRuledBand(spline, spline);
        var support = new CylinderSurface3d(Frame3d.Identity, radius);
        await Assert.That(band.IsWithinStripSupport(band.ActiveSurfaceBounds, support, 0, fit, default)).IsTrue();

        // Ordered controls in an angular sector give forward angular velocity on the entire span.
        // The net turns once, so the radial enclosure bounds the enclosed area by two disks.
        var knots = spline.Knots.ToArray().Distinct().ToArray();
        var runsForward = true;
        var sweep = 0d;
        for (var i = 1; i < knots.Length; i++)
        {
            var piece = spline.Extract(new(knots[i - 1], knots[i]));
            var poles = piece.ControlPoints;
            for (var a = 0; a < poles.Length; a++)
            for (var b = a + 1; b < poles.Length; b++)
                runsForward &= Cross(poles[a], poles[b]).Low > 0;
            var first = poles[0];
            var last = poles[^1];
            sweep += Math.Atan2(Cross(first, last).Low, first.X * last.X + first.Y * last.Y);
        }
        await Assert.That(runsForward).IsTrue();
        await Assert.That(sweep).IsEqualTo(Math.Tau).Within(1e-12);
        var annulusBound = Math.PI * fit * (2 * radius + fit);
        await Assert.That(disk.GetSurfaceArea(1e-8)).IsEqualTo(Math.PI * radius * radius).Within(annulusBound);

        static RoundedInterval Cross(Point3d a, Point3d b) =>
            ((RoundedInterval)a.X).TightMultiply(b.Y).TightSubtract(((RoundedInterval)a.Y).TightMultiply(b.X));
    }

    private static async Task CheckFallback(BrepRecord record)
    {
        var expected = CadIrGeometryWriter.WriteBody(WithoutCircleLabel(record), Prefix);
        var written = CadIrGeometryWriter.WriteBody(record, Prefix);
        await Assert.That(written.AsSpan().SequenceEqual(expected)).IsTrue();
        var model = Parse(written);
        await Assert.That(Find(model, "curves", Prefix + ":curve#0")["geometry"]!["kind"]!.GetValue<string>())
            .IsEqualTo("nurbs");
    }

    private static async Task CheckArcPcurves(JsonObject unnamed, JsonObject written, EdgeRecord arc, int expectedOccurrences)
    {
        var occurrences = written["coedges"]!.AsArray().Where(row => row!["edge"]!.GetValue<string>() == ArcEdge).ToArray();
        await Assert.That(occurrences.Length).IsEqualTo(expectedOccurrences);
        foreach (var coedge in occurrences)
        {
            var use = coedge!;
            var baselineUse = Find(unnamed, "coedges", use["id"]!.GetValue<string>());
            await Assert.That(JsonNode.DeepEquals(use, baselineUse)).IsTrue();
            var reversed = use["sense"]!.GetValue<string>() == "reversed";
            var link = use["pcurves"]![0]!;
            await Assert.That(link["parameter_range"]![0]!.GetValue<double>()).IsEqualTo(reversed ? arc.End : arc.Start);
            await Assert.That(link["parameter_range"]![1]!.GetValue<double>()).IsEqualTo(reversed ? arc.Start : arc.End);
            var pcurveId = link["pcurve"]!.GetValue<string>();
            var raw = Find(written, "pcurves", pcurveId);
            await Assert.That(JsonNode.DeepEquals(raw, Find(unnamed, "pcurves", pcurveId))).IsTrue();
            var knots = raw["geometry"]!["knots"]!.AsArray().Select(knot => knot!.GetValue<double>());
            await Assert.That(knots.SequenceEqual(((SplineCurveRecord)arc.Curve).Knots)).IsTrue();
        }
    }

    private static async Task<BrepRecord> ReadStrict(byte[] output)
    {
        var reopened = CadIrGeometryReader.ReadBodies(output);
        await Assert.That(reopened.Failures.Select(failure => failure.Message).ToArray()).IsEmpty();
        var region = reopened.Regions.Single().Record;
        region.ValidateTopology(requireMatchingTrimParameters: true);
        return region;
    }

    private static BrepRecord CreateSector(int quarters, bool clipped = false, bool nonuniform = false,
        double centerX = 0, double radius = 10)
    {
        var firstQuarter = clipped ? -1 : 0;
        var spanCount = quarters - firstQuarter;
        var stations = nonuniform ? new[] { 0d, .01, .02, 1 } : Enumerable.Range(0, spanCount + 1).Select(i => (double)i).ToArray();
        var uvControls = ImmutableArray.CreateBuilder<Coordinate3>(2 * spanCount + 1);
        var weights = ImmutableArray.CreateBuilder<double>(uvControls.Capacity);
        var knots = ImmutableArray.CreateBuilder<double>(uvControls.Capacity + 3);

        var first = Cardinal(firstQuarter);
        uvControls.Add(first);
        weights.Add(1);
        knots.Add(stations[0]);
        for (var span = 0; span < spanCount; span++)
        {
            var last = Cardinal(firstQuarter + span + 1);
            uvControls.Add(new(first.X + last.X, first.Y + last.Y, 0));
            uvControls.Add(last);
            var lastSpanScale = nonuniform && span == spanCount - 1 ? 50 : 1;
            weights.Add(Math.Sqrt(.5) * lastSpanScale);
            weights.Add(lastSpanScale * lastSpanScale);
            knots.Add(stations[span]);
            knots.Add(stations[span]);
            first = last;
        }
        knots.Add(stations[^1]);
        knots.Add(stations[^1]);
        knots.Add(stations[^1]);

        var authored = new SplineCurveRecord(2, uvControls.ToImmutable(), knots.ToImmutable(), weights.ToImmutable());
        var spatial = authored with { Controls = [.. authored.Controls.Select(Place)] };
        var firstStation = stations[-firstQuarter];
        var lastStation = stations[^1];
        var closed = quarters % 4 == 0;
        var arc = new EdgeRecord(spatial, firstStation, lastStation, 0, closed ? 0 : 1, false, null)
        {
            CurveLabel = new CircleRecord(new(centerX, 0, 0), new(1, 0, 0), new(0, 1, 0), radius),
        };

        var arcTrim = new TrimRecord(0, null, false, authored)
        {
            ParameterInterval = clipped ? new TrimIntervalRecord(firstStation, lastStation) : null,
        };
        ImmutableArray<VertexRecord> vertices = closed ? [new(Place(Cardinal(0)), null)] :
            [new(Place(Cardinal(0)), null), new(Place(Cardinal(quarters)), null), new(Place(default), null)];
        ImmutableArray<EdgeRecord> edges = closed ? [arc] :
            [arc, Segment(vertices, 1, 2), Segment(vertices, 2, 0)];
        ImmutableArray<TrimRecord> trims = closed ? [arcTrim] :
            [arcTrim, SegmentTrim(1, Cardinal(quarters), default), SegmentTrim(2, default, Cardinal(0))];

        var face = FaceRecord.FromPlane(new PlaneSurfaceRecord(new(centerX, 0, 0), new(1, 0, 0), new(0, 1, 0)),
            new(-radius, -radius, radius, radius), [0]);
        return new(BrepRecord.CurrentVersion, vertices, edges, [new(trims)], [face], [new([new(0, false)], [])],
            [new(true, false, [new(0, false)])]);

        Coordinate3 Place(Coordinate3 point) => point with { X = point.X + centerX };
        Coordinate3 Cardinal(int quarter) => (((quarter % 4) + 4) % 4) switch
        {
            0 => new(radius, 0, 0),
            1 => new(0, radius, 0),
            2 => new(-radius, 0, 0),
            _ => new(0, -radius, 0),
        };
    }

    private static BrepRecord AttachOuterQuarterFace(BrepRecord input, bool shiftRawStations)
    {
        ImmutableArray<VertexRecord> addedVertices = [new(new(20, 0, 0), null), new(new(20, 20, 0), null),
            new(new(0, 20, 0), null)];
        var vertices = input.Vertices.AddRange(addedVertices);
        var outerArc = input.Loops[0].Trims[0] with { IsReversed = true };
        if (shiftRawStations)
        {
            var curve = (SplineCurveRecord)outerArc.ParameterCurve;
            outerArc = outerArc with { ParameterCurve = curve with { Knots = [.. curve.Knots.Select(knot => knot + 4)] } };
        }
        var outer = input.Faces[0] with { Loops = [1], ModeledDomain = new(0, 0, 20, 20) };
        return input with
        {
            Vertices = vertices,
            Edges = input.Edges.AddRange(ImmutableArray.Create<EdgeRecord>(Segment(vertices, 0, 3), Segment(vertices, 3, 4),
                Segment(vertices, 4, 5), Segment(vertices, 5, 1))),
            Loops = input.Loops.Add(new([outerArc, SegmentTrim(3, vertices[0].Point, vertices[3].Point),
                SegmentTrim(4, vertices[3].Point, vertices[4].Point), SegmentTrim(5, vertices[4].Point, vertices[5].Point),
                SegmentTrim(6, vertices[5].Point, vertices[1].Point)])),
            Faces = input.Faces.Add(outer),
            Shells = [new([new(0, false), new(1, false)], [])],
        };
    }

    private static EdgeRecord Segment(ImmutableArray<VertexRecord> vertices, int first, int last) =>
        new(new SegmentRecord(vertices[first].Point, vertices[last].Point), 0, 1, first, last, false, null);

    private static TrimRecord SegmentTrim(int edge, Coordinate3 first, Coordinate3 last) =>
        new(edge, null, false, new SplineCurve2dRecord(1, [new(first.X, first.Y), new(last.X, last.Y)], [0, 0, 1, 1]));

    private static BrepRecord WithoutCircleLabel(BrepRecord record) =>
        record with { Edges = record.Edges.SetItem(0, record.Edges[0] with { CurveLabel = null }) };

    private static JsonObject Parse(byte[] output) => JsonNode.Parse(output)!["model"]!.AsObject();

    private static JsonObject Find(JsonObject model, string table, string id) =>
        model[table]!.AsArray().Single(row => row!["id"]!.GetValue<string>() == id)!.AsObject();
}
