// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Clips the radius-5, height-8 cone from solidcore-cadir/src/write/tests.rs away from the apex.

using System.Text.Json.Nodes;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.CadIr;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class CadIrConePatchWriterTests
{
    private const string Prefix = "toolkit:cone-patch";
    private const double Radius = 5;
    private const double Slope = -5d / 8;
    private const double Lower = 2;
    private const double Upper = 6;
    private static readonly FrameRecord Standard = new(new(0, 0, 0), new(1, 0, 0), new(0, 1, 0));
    private static readonly FrameRecord Tipped = new(new(1, 2, 3), new(.6, .8, 0), new(0, 0, 1));

    /// <summary>Writes both circular rims and generators in the original longitude and axial-height chart.</summary>
    [Test]
    [Arguments(0, 0, false, 1)]
    [Arguments(1, 2, true, 1)]
    [Arguments(0, 0, false, 2)]
    [Arguments(1, 2, true, 2)]
    public async Task Should_write_two_circles_and_two_generators_in_the_cone_chart(int quarter, int firstSide, bool tipped, int quarters)
    {
        var frame = tipped ? Tipped : Standard;
        var origin = new Point3d(frame.Origin.X, frame.Origin.Y, frame.Origin.Z);
        var x = new Vector3d(frame.XAxis.X, frame.XAxis.Y, frame.XAxis.Z);
        var y = new Vector3d(frame.YAxis.X, frame.YAxis.Y, frame.YAxis.Z);
        var axis = x.Cross(y);
        var source = Patch(quarter, firstSide, frame, quarters: quarters);
        source.ValidateTopology(requireMatchingTrimParameters: true);
        var written = CadIrGeometryWriter.WriteBody(source, Prefix);
        var model = ReadModel(written);
        var original = ReadModel(CadIrGeometryWriter.WriteBody(WithoutConeLabel(source), Prefix));
        var surface = model["surfaces"]!.AsArray().Single()!["geometry"]!;
        await Assert.That(surface["kind"]!.GetValue<string>()).IsEqualTo("cone");
        await Assert.That(surface["radius"]!.GetValue<double>()).IsEqualTo(Radius);
        await Assert.That(surface["ratio"]!.GetValue<double>()).IsEqualTo(1d);
        await Assert.That(surface["half_angle"]!.GetValue<double>()).IsEqualTo(Math.Atan(Slope));
        await Assert.That(ReadPoint(surface["origin"]!)).IsEqualTo(origin);
        var writtenAxis = ReadVector(surface["axis"]!);
        await Assert.That(writtenAxis.X).IsEqualTo(axis.X).Within(1e-15);
        await Assert.That(writtenAxis.Y).IsEqualTo(axis.Y).Within(1e-15);
        await Assert.That(writtenAxis.Z).IsEqualTo(axis.Z).Within(1e-15);
        await Assert.That(ReadVector(surface["ref_direction"]!)).IsEqualTo(x);
        await Assert.That(JsonNode.DeepEquals(original["loops"], model["loops"])).IsTrue();

        var coedges = model["coedges"]!.AsArray();
        var originalCoedges = original["coedges"]!.AsArray();
        await Assert.That(coedges.Count).IsEqualTo(4);
        var quarterTurn = Math.PI / 2;
        var sweep = quarters * quarterTurn;
        var uStart = quarter * quarterTurn;
        var uEnd = (quarter + quarters) * quarterTurn;
        var rulingLength = (Upper - Lower) * Math.Sqrt(1 + Slope * Slope);
        for (var i = 0; i < coedges.Count; i++)
        {
            var use = coedges[i]!;
            foreach (var field in new[] { "id", "owner_loop", "edge", "sense", "radial_next" })
                await Assert.That(JsonNode.DeepEquals(use[field], originalCoedges[i]![field])).IsTrue();

            var ordinal = (firstSide + i) % 4;
            var circle = (ordinal & 1) == 0;
            var high = ordinal is 1 or 2;
            var carrier = Find(model, "edges", use["edge"]!.GetValue<string>())["carrier"]!;
            var geometry = Find(model, "curves", carrier["curve"]!.GetValue<string>())["geometry"]!;
            await Assert.That(geometry["kind"]!.GetValue<string>()).IsEqualTo(circle ? "circle" : "line");
            var start = carrier["param_range"]![0]!.GetValue<double>();
            var end = carrier["param_range"]![1]!.GetValue<double>();
            await Assert.That(start).IsEqualTo(circle ? uStart : 0d).Within(1e-13);
            await Assert.That(end).IsEqualTo(circle ? uEnd : rulingLength).Within(1e-13);
            var link = use["pcurves"]!.AsArray().Single()!;
            var pcurve = Find(model, "pcurves", link["pcurve"]!.GetValue<string>())["geometry"]!;
            await Assert.That(pcurve["degree"]!.GetValue<int>()).IsEqualTo(1);
            var poles = pcurve["poles"]!["points"]!.AsArray();
            var first = ReadUv(poles[0]!);
            var last = ReadUv(poles[1]!);
            var highOrLowU = high ? uEnd : uStart;
            var highOrLowV = high ? Upper : Lower;
            await Assert.That(first).IsEqualTo(circle ? new(uStart, highOrLowV) : new(highOrLowU, Lower));
            await Assert.That(last).IsEqualTo(circle ? new(uEnd, highOrLowV) : new(highOrLowU, Upper));
            var knots = pcurve["knots"]!.AsArray().Select(value => value!.GetValue<double>());
            await Assert.That(knots.SequenceEqual(new[] { start, start, end, end })).IsTrue();
            await Assert.That(link["parameter_range"]![0]!.GetValue<double>()).IsEqualTo(ordinal >= 2 ? end : start);
            await Assert.That(link["parameter_range"]![1]!.GetValue<double>()).IsEqualTo(ordinal >= 2 ? start : end);

            for (var station = 0; station <= 8; station++)
            {
                var fraction = station / 8d;
                var parameter = double.Lerp(start, end, fraction);
                var u = double.Lerp(first.X, last.X, fraction);
                var v = double.Lerp(first.Y, last.Y, fraction);
                var radius = Radius + Slope * v;
                var expected = origin.Along(axis, v).Along(x, radius * Math.Cos(u)).Along(y, radius * Math.Sin(u));
                var point = EvaluateCarrier(geometry, circle, parameter);
                await Assert.That(point.OffsetFrom(expected).Length).IsLessThan(1e-11);
            }
        }

        var imported = CadIrGeometryReader.ReadBodies(written);
        await Assert.That(imported.Failures.IsEmpty).IsTrue().Because(string.Join(" | ", imported.Failures.Select(issue => issue.Message)));
        var record = imported.Regions.Single().Record;
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((1, 4, 4));
        var face = body.Faces[0];
        await Assert.That(face.SurfaceLabel is ConeFaceLabel).IsTrue();
        for (var i = 0; i < body.Edges.Length; i++)
            await Assert.That(body.GetRadialEdgeUses(new(i)).Length).IsEqualTo(1);
        var loop = face.Loops[0];
        for (var i = 0; i < 4; i++)
        {
            var trim = body.GetLoopTrim(new(new(0), false), loop, i);
            var guide = trim.UvCurve!;
            var edge = body.GetEdge(trim.Edge!.Value);
            for (var station = 0; station <= 8; station++)
            {
                var fraction = station / 8d;
                var uv = guide.Evaluate(double.Lerp(guide.DomainStart, guide.DomainEnd, fraction));
                var modelPoint = edge.Curve.Evaluate(edge.Interval.Evaluate(fraction));
                await Assert.That(face.Surface.Evaluate(uv.X, uv.Y).OffsetFrom(modelPoint).Length).IsLessThan(Brep.DefaultTolerance);
            }
        }
        var area = sweep * rulingLength * (Radius + Lower * Slope + Radius + Upper * Slope) / 2;
        await Assert.That(body.GetSurfaceArea(1e-7)).IsEqualTo(area).Within(2e-5);
    }

    /// <summary>Retains every spline when a changed net or rim fails the exact carrier proof.</summary>
    [Test]
    [Arguments(false, 1)]
    [Arguments(true, 1)]
    [Arguments(false, 2)]
    [Arguments(true, 2)]
    public async Task Should_keep_all_splines_when_the_net_or_one_boundary_disagrees(bool edgeChanged, int quarters)
    {
        var source = Patch(0, 0, Standard, quarters: quarters);
        if (edgeChanged)
        {
            var edge = source.Edges[0];
            var curve = (SplineCurveRecord)edge.Curve;
            var index = curve.Controls.Length - 2;
            var controls = curve.Controls.SetItem(index, curve.Controls[index] with { Z = curve.Controls[index].Z + .01 });
            source = source with { Edges = source.Edges.SetItem(0, edge with { Curve = curve with { Controls = controls } }) };
        }
        else
        {
            var face = source.Faces[0];
            var spline = face.Surface!;
            var index = 2 * quarters;
            var controls = spline.Controls.SetItem(index, spline.Controls[index] with { Z = spline.Controls[index].Z + .01 });
            source = source with { Faces = [face with { Surface = spline with { Controls = controls } }] };
        }

        await AssertSplineFallback(source);
    }

    [Test]
    public async Task Should_keep_the_splines_when_a_rim_radius_is_below_the_document_tolerance()
    {
        var source = Patch(0, 0, Standard, upper: 7.999);
        source.ValidateTopology(requireMatchingTrimParameters: true);
        await AssertSplineFallback(source, .001);
    }

    [Test]
    public async Task Should_keep_the_splines_when_the_wire_frame_shears_the_authored_cone()
    {
        var frame = new FrameRecord(new(0, 0, 0), new(1, 0, 0), new(5e-10, 1, 0));
        var source = Patch(0, 0, frame);
        source.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(source.Vertices[1].Point.X).IsEqualTo(3.75 * 5e-10).Within(1e-14);
        await AssertSplineFallback(source);
    }

    private static async Task AssertSplineFallback(BrepRecord source, double tolerance = Brep.DefaultTolerance)
    {
        var fallback = CadIrGeometryWriter.WriteBodies([new(WithoutConeLabel(source), Prefix)], tolerance);
        var written = CadIrGeometryWriter.WriteBodies([new(source, Prefix)], tolerance);
        await Assert.That(written.SequenceEqual(fallback)).IsTrue();
        var model = ReadModel(written);
        await Assert.That(model["surfaces"]![0]!["geometry"]!["kind"]!.GetValue<string>()).IsEqualTo("nurbs");
        await Assert.That(model["curves"]!.AsArray().All(curve => curve!["geometry"]!["kind"]!.GetValue<string>() == "nurbs")).IsTrue();
    }

    private static BrepRecord Patch(int quarter, int firstSide, FrameRecord frame, double upper = Upper, int quarters = 1)
    {
        var startAngle = quarter * (Math.PI / 2);
        var endAngle = (quarter + quarters) * (Math.PI / 2);
        var halfAngle = Math.Atan(Slope);
        var label = new ConeFaceLabel(FrameConverter.ToKernel(frame), Radius, halfAngle);
        var form = SurfaceSplineForm.Create(label, new(startAngle, Lower, endAngle, upper));
        var spline = form.Spline;
        var domain = form.ModeledDomain;
        Point2d[] corners = [domain.Min, new(domain.Max.X, domain.Min.Y), domain.Max, new(domain.Min.X, domain.Max.Y)];
        var vertices = corners.Select(point => spline.Evaluate(point.X, point.Y))
            .Select(point => new VertexRecord(new(point.X, point.Y, point.Z), null));
        var sides = new[]
        {
            (form.CreateIsoTrimAtV(domain.Min.Y), Start: 0, End: 1),
            (form.CreateIsoTrimAtU(domain.Max.X), Start: 1, End: 2),
            (form.CreateIsoTrimAtV(domain.Max.Y), Start: 3, End: 2),
            (form.CreateIsoTrimAtU(domain.Min.X), Start: 0, End: 3),
        };
        var edges = sides.Select(side => new EdgeRecord(BrepConverter.WriteCurve(side.Item1.Curve),
            side.Item1.Curve.DomainStart, side.Item1.Curve.DomainEnd, side.Start, side.End, false, null));
        var trims = Enumerable.Range(0, 4).Select(i => (firstSide + i) % 4)
            .Select(i => new TrimRecord(i, null, i >= 2, UvCurveConverter.ToRecord(sides[i].Item1.Trim)));
        var face = new FaceRecord(SurfaceConverter.WriteSpline(spline), [0], false, null)
        {
            SurfaceLabel = new ConeSurfaceRecord(frame, Radius, halfAngle),
            ModeledDomain = new(domain.Min.X, domain.Min.Y, domain.Max.X, domain.Max.Y),
        };
        return new(BrepRecord.CurrentVersion, [.. vertices], [.. edges], [new([.. trims])], [face],
            [new([new(0, false)], [])], [new(true, false, [new(0, false)])]);
    }

    private static Point3d EvaluateCarrier(JsonNode geometry, bool circle, double parameter)
    {
        if (!circle)
            return ReadPoint(geometry["origin"]!).Along(ReadVector(geometry["direction"]!), parameter);

        var center = ReadPoint(geometry["center"]!);
        var x = ReadVector(geometry["ref_direction"]!);
        var y = ReadVector(geometry["axis"]!).Cross(x);
        var radius = geometry["radius"]!.GetValue<double>();
        return center.Along(x, radius * Math.Cos(parameter)).Along(y, radius * Math.Sin(parameter));
    }

    private static BrepRecord WithoutConeLabel(BrepRecord source) => source with { Faces = [source.Faces[0] with { SurfaceLabel = null }] };

    private static JsonObject ReadModel(byte[] bytes) => JsonNode.Parse(bytes)!["model"]!.AsObject();

    private static JsonNode Find(JsonObject model, string table, string id) =>
        model[table]!.AsArray().Single(row => row!["id"]!.GetValue<string>() == id)!;

    private static Point3d ReadPoint(JsonNode point) =>
        new(point["x"]!.GetValue<double>(), point["y"]!.GetValue<double>(), point["z"]!.GetValue<double>());

    private static Vector3d ReadVector(JsonNode vector) =>
        new(vector["x"]!.GetValue<double>(), vector["y"]!.GetValue<double>(), vector["z"]!.GetValue<double>());

    private static Point2d ReadUv(JsonNode uv) => new(uv["u"]!.GetValue<double>(), uv["v"]!.GetValue<double>());
}
