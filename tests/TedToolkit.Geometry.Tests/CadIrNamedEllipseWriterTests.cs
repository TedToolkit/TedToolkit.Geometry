using System.Collections.Immutable;
using System.Text.Json.Nodes;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.CadIr;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class CadIrNamedEllipseWriterTests
{
    private const string Prefix = "toolkit:named-ellipse";
    private const string ArcId = Prefix + ":edge#0";
    private static readonly Coordinate3 Center = new(1, 2, 3);
    private static readonly Coordinate3 X = new(0, 0, 1);
    private static readonly Coordinate3 Y = new(0, 1, 0);

    [Test]
    [Arguments(false, 1, true)]
    [Arguments(true, 1, false)]
    [Arguments(true, 3, false)]
    [Arguments(false, 4, false)]
    public async Task Should_write_signed_elliptical_carriers_in_the_major_axis_chart(bool minorFirst, int quarters, bool clipped)
    {
        var (xRadius, yRadius) = minorFirst ? (1.5, 3d) : (3d, 1.5);
        var record = CreateSector(xRadius, yRadius, quarters, clipped, uneven: quarters == 3);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var baseline = Parse(CadIrGeometryWriter.WriteBody(WithoutLabel(record), Prefix));
        var output = CadIrGeometryWriter.WriteBody(record, Prefix);
        var written = Parse(output);
        var arena = Find(written, "edges", ArcId)["carrier"]!;
        var geometry = Find(written, "curves", arena["curve"]!.GetValue<string>())["geometry"]!;
        await Assert.That(geometry["kind"]!.GetValue<string>()).IsEqualTo("ellipse");
        await Assert.That(ReadCoordinate(geometry["center"]!)).IsEqualTo(Center);
        await Assert.That(ReadCoordinate(geometry["axis"]!)).IsEqualTo(new Coordinate3(-1, 0, 0));
        await Assert.That(ReadCoordinate(geometry["major_direction"]!)).IsEqualTo(minorFirst ? Y : X);
        await Assert.That(geometry["major_radius"]!.GetValue<double>()).IsEqualTo(3);
        await Assert.That(geometry["minor_radius"]!.GetValue<double>()).IsEqualTo(1.5);

        // The native CADIR phase fixture keeps physical points while moving a minor-first
        // ellipse's angles back pi/2. The first-turn rule then wraps an authored zero.
        var first = minorFirst ? 3 * Math.PI / 2 : 0;
        var sweep = quarters * Math.PI / 2;
        await Assert.That(arena["param_range"]![0]!.GetValue<double>()).IsEqualTo(first).Within(1e-13);
        await Assert.That(arena["param_range"]![1]!.GetValue<double>()).IsEqualTo(first + sweep).Within(1e-13);
        await CheckRawStations(record.Edges[0], baseline, written);

        var reopened = await ReadStrict(output);
        var edgeIndex = Enumerable.Range(0, reopened.Edges.Length).Single(i => reopened.Edges[i].Curve is EllipseRecord);
        var restored = reopened.Edges[edgeIndex];
        await Assert.That(restored.Start).IsEqualTo(first).Within(1e-13);
        await Assert.That(restored.End).IsEqualTo(first + sweep).Within(1e-13);
        await Assert.That(restored.StartVertex == restored.EndVertex).IsEqualTo(quarters == 4);
        var body = BrepConverter.ToKernel(reopened, validateTopology: true);
        var edge = body.GetEdge(new(edgeIndex));
        var face = body.GetFace(new(0));
        await Assert.That(face.Loops.Length).IsEqualTo(1);
        var trim = body.GetLoop(face.Loops[0]).Edges.ToArray().Single(use => use.Edge.Index == edgeIndex).ParameterCurve;
        var fit = reopened.Tolerance!.Value;
        for (var i = 0; i <= 64; i++)
        {
            var fraction = i / 64d;
            var authorAngle = sweep * fraction;
            var expected = new Point3d(1, 2 + yRadius * Math.Sin(authorAngle), 3 + xRadius * Math.Cos(authorAngle));
            var wireAngle = edge.Interval.Evaluate(fraction);
            var actual = edge.Curve.Evaluate(wireAngle);
            var uv = trim.Evaluate(wireAngle);
            await Assert.That(actual.OffsetFrom(expected).Length).IsLessThan(1e-11);
            await Assert.That(face.Surface.Evaluate(uv.X, uv.Y).OffsetFrom(actual).Length).IsLessThanOrEqualTo(fit);
        }
        if (quarters == 4)
            await CheckFullEllipseArea(body, edge, trim, (EllipseRecord)restored.Curve, reopened.Faces[0].Plane, fit);
        else
            await Assert.That(body.GetSurfaceArea(1e-8)).IsEqualTo(.5 * xRadius * yRadius * sweep).Within(3e-5);

        if (clipped)
            await CheckArchivedTiltedQuarter(record.Edges[0]);
    }

    [Test]
    public async Task Should_keep_the_exact_spline_for_a_wrong_elliptical_locus_with_matching_endpoints()
    {
        var body = CreateSector(3, 1.5, 1);
        var edge = body.Edges[0];
        var spatial = (SplineCurveRecord)edge.Curve;
        var loop = body.Loops[0];
        var trim = loop.Trims[0];
        var raw = (SplineCurveRecord)trim.ParameterCurve;
        spatial = spatial with { Controls = spatial.Controls.SetItem(1, spatial.Controls[1] with { Z = 6.025 }) };
        raw = raw with { Controls = raw.Controls.SetItem(1, raw.Controls[1] with { X = 3.025 }) };
        var changed = body with
        {
            Edges = body.Edges.SetItem(0, edge with { Curve = spatial }),
            Loops = [loop with { Trims = loop.Trims.SetItem(0, trim with { ParameterCurve = raw }) }],
        };

        var reopened = await ReadStrict(await CheckFallback(changed));
        await Assert.That(reopened.Edges.Any(item => item.Curve is SplineCurveRecord or HomogeneousSplineCurveRecord)).IsTrue();
    }

    [Test]
    public async Task Should_keep_the_spline_when_a_named_ellipse_points_against_the_form_or_the_form_turns_twice()
    {
        var body = CreateSector(1.5, 3, 1);
        var edge = body.Edges[0];
        var label = (EllipseRecord)edge.CurveLabel!;
        var reversed = body with { Edges = body.Edges.SetItem(0, edge with { CurveLabel = label with { YAxis = new(0, -1, 0) } }) };
        await ReadStrict(await CheckFallback(reversed));
        await CheckFallback(CreateSector(3, 1.5, 8));
    }

    [Test]
    public async Task Should_keep_the_spline_when_the_authored_pcurve_uses_other_stations()
    {
        var body = CreateSector(1.5, 3, 1);
        var loop = body.Loops[0];
        var trim = loop.Trims[0];
        var raw = (SplineCurveRecord)trim.ParameterCurve;
        var shifted = raw with { Knots = [.. raw.Knots.Select(knot => knot + 4)] };
        var changed = body with { Loops = [loop with { Trims = loop.Trims.SetItem(0, trim with { ParameterCurve = shifted }) }] };

        await ReadStrict(await CheckFallback(changed));
    }

    private static async Task CheckFullEllipseArea(Brep body, BrepEdge edge, ICurve3d trim,
        EllipseRecord ellipse, PlanarSurfaceRecord? plane, double fit)
    {
        await Assert.That(plane).IsEqualTo(new PlaneSurfaceRecord(ellipse.Center, ellipse.XAxis, ellipse.YAxis));
        await Assert.That(ellipse.XAxis).IsEqualTo(X);
        await Assert.That(ellipse.YAxis).IsEqualTo(Y);
        if (!CertifiedCurveSegments.TryRead(trim, edge.Interval, reversed: false, subdivisionDepth: 1, out var pieces) ||
            pieces.Any(piece => piece.Any(control => control.Weight != (RoundedInterval)1)))
            throw new InvalidOperationException("The ellipse trim must have a bounded polynomial fit.");

        // In the decoded ellipse chart the axes are orthonormal. Dividing the UV coordinates by
        // the semiaxes puts the fitted boundary on the unit-circle scale, with interval rounding.
        var minimumSquared = double.PositiveInfinity;
        var maximumSquared = double.NegativeInfinity;
        var forward = true;
        var turn = 0d;
        RoundedVector3d? start = null;
        var end = default(RoundedVector3d);
        foreach (var piece in pieces)
        {
            var x = piece.Select(control => control.X.TightDivide(ellipse.XRadius)).ToArray();
            var y = piece.Select(control => control.Y.TightDivide(ellipse.YRadius)).ToArray();
            var xx = RoundedBernstein.Product(x, x);
            var yy = RoundedBernstein.Product(y, y);
            for (var i = 0; i < xx.Length; i++)
            {
                var squared = xx[i].TightAdd(yy[i]);
                minimumSquared = Math.Min(minimumSquared, squared.Low);
                maximumSquared = Math.Max(maximumSquared, squared.High);
            }

            // The ordered control pairs bound the sign of the angular derivative on this span.
            for (var i = 0; i < x.Length - 1; i++)
            for (var j = i + 1; j < x.Length; j++)
                forward &= Cross(x[i], y[i], x[j], y[j]).Low > 0;
            var cross = Cross(x[0], y[0], x[^1], y[^1]);
            var dot = x[0].TightMultiply(x[^1]).TightAdd(y[0].TightMultiply(y[^1]));
            turn += Math.Atan2(cross.Low, dot.High);
            start ??= new RoundedVector3d(x[0], y[0], 0);
            end = new(x[^1], y[^1], 0);
        }
        await Assert.That(forward).IsTrue();
        await Assert.That(turn).IsEqualTo(Math.Tau).Within(1e-11);
        await Assert.That(minimumSquared).IsGreaterThan(0);

        // Include the seam's closing segment, which can differ by evaluation roundoff.
        var closure = (end - start!.Value).ScaledLength().High;
        var low = ((RoundedInterval)Math.BitDecrement(Math.Sqrt(minimumSquared))).TightSubtract(closure).Low;
        var high = Math.BitIncrement(Math.Sqrt(maximumSquared));
        var radii = new RoundedInterval(low, high);
        var normalizedFit = ((RoundedInterval)fit).TightDivide(Math.Min(ellipse.XRadius, ellipse.YRadius)).Low;
        await Assert.That(radii.TightSubtract(1).Magnitude).IsLessThanOrEqualTo(normalizedFit);

        // The simple one-turn loop lies between these two disks. The inverse change of
        // coordinates scales the area by the product of the original semiaxes.
        var areaBounds = RoundedInterval.Outward(Math.PI, Math.PI).TightMultiply(ellipse.XRadius)
            .TightMultiply(ellipse.YRadius).TightMultiply(radii.Square());
        var area = body.GetSurfaceArea(1e-8);
        await Assert.That(area).IsGreaterThanOrEqualTo(areaBounds.Low);
        await Assert.That(area).IsLessThanOrEqualTo(areaBounds.High);

        static RoundedInterval Cross(RoundedInterval x, RoundedInterval y, RoundedInterval nextX, RoundedInterval nextY) =>
            x.TightMultiply(nextY).TightSubtract(y.TightMultiply(nextX));
    }

    private static async Task CheckArchivedTiltedQuarter(EdgeRecord arc)
    {
        // The historical capture records the authored rational form's points and stations.
        // It does not record CADIR output. This fixture adds the planar carrier and radial legs.
        var rust = await SolidCoreReference.ReadObservations("conic_form", "TEDTOOLKIT_CONIC_FORM_SOLIDCORE_REFERENCE");
        var values = rust["tilted-ellipse"];
        await Assert.That(arc.Start).IsEqualTo(values[1]);
        await Assert.That(arc.End).IsEqualTo(values[2]);
        var source = (SplineCurveRecord)arc.Curve;
        var points = source.Controls.Select(point => new Point3d(point.X, point.Y, point.Z)).ToArray();
        var form = new BSplineCurve(source.Degree, points, source.Knots.AsSpan(), source.Weights.AsSpan());
        for (var i = 0; i < 3; i++)
        {
            var t = double.Lerp(arc.Start, arc.End, i / 2d);
            var point = form.Evaluate(t);
            var expected = new Point3d(values[5 + 6 * i], values[6 + 6 * i], values[7 + 6 * i]);
            await Assert.That(point.OffsetFrom(expected).Length).IsLessThan(1e-12);
        }
    }

    private static async Task CheckRawStations(EdgeRecord arc, JsonObject baseline, JsonObject written)
    {
        var uses = written["coedges"]!.AsArray().Where(row => row!["edge"]!.GetValue<string>() == ArcId).ToArray();
        await Assert.That(uses.Length).IsEqualTo(1);
        var use = uses[0]!;
        await Assert.That(JsonNode.DeepEquals(use, Find(baseline, "coedges", use["id"]!.GetValue<string>()))).IsTrue();
        var link = use["pcurves"]![0]!;
        var reversed = use["sense"]!.GetValue<string>() == "reversed";
        await Assert.That(link["parameter_range"]![0]!.GetValue<double>()).IsEqualTo(reversed ? arc.End : arc.Start);
        await Assert.That(link["parameter_range"]![1]!.GetValue<double>()).IsEqualTo(reversed ? arc.Start : arc.End);
        var id = link["pcurve"]!.GetValue<string>();
        var pcurve = Find(written, "pcurves", id);
        await Assert.That(JsonNode.DeepEquals(pcurve, Find(baseline, "pcurves", id))).IsTrue();
        var knots = pcurve["geometry"]!["knots"]!.AsArray().Select(knot => knot!.GetValue<double>());
        await Assert.That(knots.SequenceEqual(((SplineCurveRecord)arc.Curve).Knots)).IsTrue();
    }

    private static async Task<byte[]> CheckFallback(BrepRecord arc)
    {
        var plain = CadIrGeometryWriter.WriteBody(WithoutLabel(arc), Prefix);
        var output = CadIrGeometryWriter.WriteBody(arc, Prefix);
        await Assert.That(output.SequenceEqual(plain)).IsTrue();
        await Assert.That(Find(Parse(output), "curves", Prefix + ":curve#0")["geometry"]!["kind"]!.GetValue<string>())
            .IsEqualTo("nurbs");
        return output;
    }

    private static async Task<BrepRecord> ReadStrict(byte[] bytes)
    {
        var result = CadIrGeometryReader.ReadBodies(bytes);
        await Assert.That(result.Failures.Select(item => item.Message).ToArray()).IsEmpty();
        var record = result.Regions.Single().Record;
        record.ValidateTopology(requireMatchingTrimParameters: true);
        return record;
    }

    private static BrepRecord CreateSector(double a, double b, int quarters, bool clipped = false, bool uneven = false)
    {
        var firstQuarter = clipped ? -1 : 0;
        var segments = quarters - firstQuarter;
        var stations = uneven ? new[] { 8d, 8.01, 8.02, 11 } :
            Enumerable.Range(0, segments + 1).Select(i => 8d + 3 * (firstQuarter + i)).ToArray();
        var controls = new List<Coordinate3>(2 * segments + 1) { Cardinal(firstQuarter) };
        var weights = new List<double>(controls.Capacity) { 1 };
        var knots = new List<double>(controls.Capacity + 3) { stations[0] };
        for (var i = 0; i < segments; i++)
        {
            var first = Cardinal(firstQuarter + i);
            var last = Cardinal(firstQuarter + i + 1);
            controls.Add(new(first.X + last.X, first.Y + last.Y, 0));
            controls.Add(last);
            var scale = uneven && i == segments - 1 ? 50 : 1;
            weights.Add(Math.Sqrt(.5) * scale);
            weights.Add(scale * scale);
            knots.Add(stations[i]);
            knots.Add(stations[i]);
        }
        knots.AddRange(new[] { stations[^1], stations[^1], stations[^1] });

        var raw = new SplineCurveRecord(2, [.. controls], [.. knots], [.. weights]);
        var spatial = raw with { Controls = [.. raw.Controls.Select(Place)] };
        var start = stations[-firstQuarter];
        var end = stations[^1];
        var closed = quarters % 4 == 0;
        var arc = new EdgeRecord(spatial, start, end, 0, closed ? 0 : 1, false, null)
        {
            CurveLabel = new EllipseRecord(Center, X, Y, a, b),
        };
        var arcTrim = new TrimRecord(0, null, false, raw) { ParameterInterval = clipped ? new TrimIntervalRecord(start, end) : null };
        var initial = Cardinal(0);
        var final = Cardinal(quarters);
        ImmutableArray<VertexRecord> vertices = closed ? [new(Place(initial), null)] :
            [new(Place(initial), null), new(Place(final), null), new(Center, null)];
        ImmutableArray<EdgeRecord> edges = closed ? [arc] :
            [arc, new(new SegmentRecord(Place(final), Center), 0, 1, 1, 2, false, null),
                new(new SegmentRecord(Center, Place(initial)), 0, 1, 2, 0, false, null)];
        ImmutableArray<TrimRecord> trims = closed ? [arcTrim] :
            [arcTrim, SegmentTrim(1, final, default), SegmentTrim(2, default, initial)];
        var face = FaceRecord.FromPlane(new PlaneSurfaceRecord(Center, X, Y), new(-a, -b, a, b), [0]);
        return new(BrepRecord.CurrentVersion, vertices, edges, [new(trims)], [face], [new([new(0, false)], [])],
            [new(true, false, [new(0, false)])]);

        Coordinate3 Cardinal(int quarter) => (((quarter % 4) + 4) % 4) switch
        {
            0 => new(a, 0, 0),
            1 => new(0, b, 0),
            2 => new(-a, 0, 0),
            _ => new(0, -b, 0),
        };

        static Coordinate3 Place(Coordinate3 p) => new(Center.X, Center.Y + p.Y, Center.Z + p.X);

        static TrimRecord SegmentTrim(int edge, Coordinate3 first, Coordinate3 last) =>
            new(edge, null, false, new SplineCurve2dRecord(1, [new(first.X, first.Y), new(last.X, last.Y)], [0, 0, 1, 1]));
    }

    private static BrepRecord WithoutLabel(BrepRecord record) =>
        record with { Edges = record.Edges.SetItem(0, record.Edges[0] with { CurveLabel = null }) };

    private static JsonObject Parse(byte[] bytes) => JsonNode.Parse(bytes)!["model"]!.AsObject();

    private static JsonObject Find(JsonObject model, string table, string id) =>
        model[table]!.AsArray().Single(row => row!["id"]!.GetValue<string>() == id)!.AsObject();

    private static Coordinate3 ReadCoordinate(JsonNode node) =>
        new(node["x"]!.GetValue<double>(), node["y"]!.GetValue<double>(), node["z"]!.GetValue<double>());
}
