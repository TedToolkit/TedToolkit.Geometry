// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Takes regular chart rectangles on the radius-6 sphere in solidcore-cadir/src/write/tests.rs.

using System.Text.Json.Nodes;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.CadIr;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class CadIrSpherePatchWriterTests
{
    private const string Prefix = "toolkit:sphere-patch";
    private const double Radius = 6;
    private static readonly FrameRecord Standard = new(new(1, 1, 1), new(1, 0, 0), new(0, 1, 0));
    private static readonly FrameRecord Tipped = new(new(1, 1, 1), new(.6, .8, 0), new(0, 0, 1));

    /// <summary>Writes circular boundary lifts over one or two longitude quarters with clipped latitude limits.</summary>
    [Test]
    [Arguments(0, 0, false, 0d, Math.PI / 4, 1)]
    [Arguments(1, 2, true, Math.PI / 12 + .07, Math.PI / 4 + .11, 1)]
    [Arguments(0, 0, false, 0d, Math.PI / 4, 2)]
    [Arguments(1, 2, true, Math.PI / 12 + .07, Math.PI / 4 + .11, 2)]
    [Arguments(0, 0, false, -Math.PI / 4, 0d, 1)]
    [Arguments(1, 2, true, -Math.PI / 4 - .11, -Math.PI / 12 - .07, 2)]
    public async Task Should_write_nonpolar_circles_and_raw_latitude_limits(int quarter, int firstSide, bool tipped,
        double lower, double upper, int quarters)
    {
        var frame = tipped ? Tipped : Standard;
        var source = Patch(quarter, firstSide, frame, lower, upper, quarters);
        source.ValidateTopology(requireMatchingTrimParameters: true);
        var inputDomain = source.Faces[0].ModeledDomain!.Value;
        var latitudeKnots = source.Faces[0].Surface!.KnotsV;
        if (lower < 0)
        {
            await Assert.That(latitudeKnots[0]).IsEqualTo(-1d);
            await Assert.That(latitudeKnots[^1]).IsEqualTo(0d);
            await Assert.That(inputDomain.VStart).IsGreaterThan(latitudeKnots[0]);
            await Assert.That(inputDomain.VEnd).IsLessThanOrEqualTo(latitudeKnots[^1]);
        }
        else
            await Assert.That(inputDomain.VEnd).IsLessThan(latitudeKnots[^1]);
        if (tipped)
        {
            var clipped = lower > 0 ? inputDomain.VStart : inputDomain.VEnd;
            var latitude = lower > 0 ? lower : upper;
            await Assert.That(Math.Abs(clipped * (Math.PI / 2) - latitude)).IsGreaterThan(1e-3);
        }

        var bytes = CadIrGeometryWriter.WriteBody(source, Prefix);
        var model = ReadModel(bytes);
        var original = ReadModel(CadIrGeometryWriter.WriteBody(WithoutSphereLabel(source), Prefix));
        var surface = model["surfaces"]!.AsArray().Single()!["geometry"]!;
        await Assert.That(surface["kind"]!.GetValue<string>()).IsEqualTo("sphere");
        await Assert.That(surface["radius"]!.GetValue<double>()).IsEqualTo(Radius);
        var center = ReadPoint(surface["center"]!);
        var axis = ReadVector(surface["axis"]!);
        var x = ReadVector(surface["ref_direction"]!);
        var y = axis.Cross(x);
        var expectedX = new Vector3d(frame.XAxis.X, frame.XAxis.Y, frame.XAxis.Z);
        var expectedY = new Vector3d(frame.YAxis.X, frame.YAxis.Y, frame.YAxis.Z);
        await Assert.That(center).IsEqualTo(new Point3d(1, 1, 1));
        await Assert.That(x).IsEqualTo(expectedX);
        await Assert.That(axis.Subtract(expectedX.Cross(expectedY)).Length).IsLessThan(1e-14);
        await Assert.That(JsonNode.DeepEquals(original["loops"], model["loops"])).IsTrue();

        var coedges = model["coedges"]!.AsArray();
        var originalCoedges = original["coedges"]!.AsArray();
        var quarterTurn = Math.PI / 2;
        var sweep = quarters * quarterTurn;
        var uStart = quarter * quarterTurn;
        var uEnd = (quarter + quarters) * quarterTurn;
        await Assert.That(coedges.Count).IsEqualTo(4);
        for (var i = 0; i < coedges.Count; i++)
        {
            var use = coedges[i]!;
            foreach (var field in new[] { "id", "owner_loop", "edge", "sense", "radial_next" })
                await Assert.That(JsonNode.DeepEquals(use[field], originalCoedges[i]![field])).IsTrue();

            var ordinal = (firstSide + i) % 4;
            var alongU = (ordinal & 1) == 0;
            var high = ordinal is 1 or 2;
            var carrier = Find(model, "edges", use["edge"]!.GetValue<string>())["carrier"]!;
            var circle = Find(model, "curves", carrier["curve"]!.GetValue<string>())["geometry"]!;
            await Assert.That(circle["kind"]!.GetValue<string>()).IsEqualTo("circle");
            var start = carrier["param_range"]![0]!.GetValue<double>();
            var end = carrier["param_range"]![1]!.GetValue<double>();
            var turn = lower < 0 ? Math.Tau : 0;
            await Assert.That(start).IsEqualTo(alongU ? uStart : lower + turn).Within(1e-13);
            await Assert.That(end).IsEqualTo(alongU ? uEnd : upper + turn).Within(1e-13);
            var link = use["pcurves"]!.AsArray().Single()!;
            var pcurve = Find(model, "pcurves", link["pcurve"]!.GetValue<string>())["geometry"]!;
            await Assert.That(pcurve["degree"]!.GetValue<int>()).IsEqualTo(1);
            var poles = pcurve["poles"]!["points"]!.AsArray();
            var first = ReadUv(poles[0]!);
            var last = ReadUv(poles[1]!);
            var sideU = high ? uEnd : uStart;
            var sideV = high ? upper : lower;
            await Assert.That(first.X).IsEqualTo(alongU ? uStart : sideU).Within(1e-13);
            await Assert.That(first.Y).IsEqualTo(alongU ? sideV : lower).Within(1e-13);
            await Assert.That(last.X).IsEqualTo(alongU ? uEnd : sideU).Within(1e-13);
            await Assert.That(last.Y).IsEqualTo(alongU ? sideV : upper).Within(1e-13);
            var knots = pcurve["knots"]!.AsArray().Select(value => value!.GetValue<double>());
            await Assert.That(knots.SequenceEqual(new[] { start, start, end, end })).IsTrue();
            await Assert.That(link["parameter_range"]![0]!.GetValue<double>()).IsEqualTo(ordinal >= 2 ? end : start);
            await Assert.That(link["parameter_range"]![1]!.GetValue<double>()).IsEqualTo(ordinal >= 2 ? start : end);

            var sectionCenter = ReadPoint(circle["center"]!);
            var sectionX = ReadVector(circle["ref_direction"]!);
            var sectionY = ReadVector(circle["axis"]!).Cross(sectionX);
            var rimRadius = circle["radius"]!.GetValue<double>();
            await Assert.That(rimRadius).IsEqualTo(alongU ? Radius * Math.Cos(sideV) : Radius).Within(1e-13);
            for (var station = 0; station <= 8; station++)
            {
                var fraction = station / 8d;
                var angle = double.Lerp(start, end, fraction);
                var point = sectionCenter.Along(sectionX, rimRadius * Math.Cos(angle)).Along(sectionY, rimRadius * Math.Sin(angle));
                var u = double.Lerp(first.X, last.X, fraction);
                var v = double.Lerp(first.Y, last.Y, fraction);
                var horizontal = Radius * Math.Cos(v);
                var expected = center.Along(x, horizontal * Math.Cos(u)).Along(y, horizontal * Math.Sin(u)).Along(axis, Radius * Math.Sin(v));
                await Assert.That(point.OffsetFrom(expected).Length).IsLessThan(1e-11);
            }
        }

        var imported = CadIrGeometryReader.ReadBodies(bytes);
        await Assert.That(imported.Failures.IsEmpty).IsTrue().Because(string.Join(" | ", imported.Failures.Select(issue => issue.Message)));
        var record = imported.Regions.Single().Record;
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((1, 4, 4));
        var face = body.Faces[0];
        await Assert.That(face.SurfaceLabel is SphereFaceLabel).IsTrue();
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
        var area = Radius * Radius * sweep * (Math.Sin(upper) - Math.Sin(lower));
        await Assert.That(body.GetSurfaceArea(1e-7)).IsEqualTo(area).Within(2e-5);
    }

    /// <summary>Keeps all spline carriers when a boundary or the support fails the exact sphere proof.</summary>
    [Test]
    [Arguments(false, 1, false)]
    [Arguments(true, 1, false)]
    [Arguments(false, 2, false)]
    [Arguments(true, 2, false)]
    [Arguments(false, 2, true)]
    [Arguments(true, 2, true)]
    public async Task Should_keep_the_spline_export_when_a_boundary_or_the_support_disagrees(bool edgeChanged, int quarters, bool south)
    {
        var source = Patch(0, 0, Standard, south ? -Math.PI / 4 : Math.PI / 12, south ? -Math.PI / 12 : Math.PI / 4, quarters);
        if (edgeChanged)
        {
            // On the wider patch change the interior control of the second longitude quarter.
            var edgeIndex = quarters == 1 ? 1 : 0;
            var edge = source.Edges[edgeIndex];
            var curve = (SplineCurveRecord)edge.Curve;
            var index = curve.Controls.Length - 2;
            var controls = curve.Controls.SetItem(index, curve.Controls[index] with { X = curve.Controls[index].X + .01 });
            source = source with { Edges = source.Edges.SetItem(edgeIndex, edge with { Curve = curve with { Controls = controls } }) };
        }
        else
        {
            var face = source.Faces[0];
            var spline = face.Surface!;
            var index = 3 * quarters + 1;
            var controls = spline.Controls.SetItem(index, spline.Controls[index] with { Z = spline.Controls[index].Z + .01 });
            source = source with { Faces = [face with { Surface = spline with { Controls = controls } }] };
        }
        await AssertSplineFallback(source);
    }

    /// <summary>Retains spline output when a rim is narrower than the document tolerance.</summary>
    [Test]
    [Arguments(1, false)]
    [Arguments(2, false)]
    [Arguments(1, true)]
    [Arguments(2, true)]
    public async Task Should_keep_the_splines_when_a_rim_is_too_close_to_a_pole(int quarters, bool south)
    {
        var source = Patch(0, 0, Standard, south ? -Math.PI / 2 + 1e-6 : Math.PI / 12,
            south ? -Math.PI / 12 : Math.PI / 2 - 1e-6, quarters);
        source.ValidateTopology(requireMatchingTrimParameters: true);
        await AssertSplineFallback(source);
    }

    /// <summary>Keeps the bounded spline for a latitude interval spanning both sides of the equator.</summary>
    [Test]
    public async Task Should_keep_the_splines_when_the_latitude_crosses_the_equator()
    {
        var source = Patch(1, 2, Tipped, -Math.PI / 12, Math.PI / 4, 2);
        source.ValidateTopology(requireMatchingTrimParameters: true);
        await AssertSplineFallback(source);
    }

    [Test]
    public async Task Should_keep_the_splines_when_the_written_axes_would_move_the_sphere()
    {
        var frame = new FrameRecord(new(1, 1, 1), new(1, 0, 0), new(5e-10, 1, 0));
        var source = Patch(0, 0, frame, 0, Math.PI / 4);
        source.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(source.Vertices[1].Point.X - 1).IsEqualTo(Radius * 5e-10).Within(1e-14);
        await AssertSplineFallback(source);
    }

    private static async Task AssertSplineFallback(BrepRecord source)
    {
        var written = CadIrGeometryWriter.WriteBody(source, Prefix);
        var fallback = CadIrGeometryWriter.WriteBody(WithoutSphereLabel(source), Prefix);
        await Assert.That(written.SequenceEqual(fallback)).IsTrue();
        var model = ReadModel(written);
        await Assert.That(model["surfaces"]![0]!["geometry"]!["kind"]!.GetValue<string>()).IsEqualTo("nurbs");
        await Assert.That(model["curves"]!.AsArray().All(curve => curve!["geometry"]!["kind"]!.GetValue<string>() == "nurbs")).IsTrue();
    }

    private static BrepRecord Patch(int quarter, int firstSide, FrameRecord frame, double lower, double upper, int quarters = 1)
    {
        var from = quarter * (Math.PI / 2);
        var to = (quarter + quarters) * (Math.PI / 2);
        var label = new SphereFaceLabel(FrameConverter.ToKernel(frame), Radius);
        var form = SurfaceSplineForm.Create(label, new(from, lower, to, upper));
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
            SurfaceLabel = new SphereSurfaceRecord(frame, Radius),
            ModeledDomain = new(domain.Min.X, domain.Min.Y, domain.Max.X, domain.Max.Y),
        };
        return new(BrepRecord.CurrentVersion, [.. vertices], [.. edges], [new([.. trims])], [face],
            [new([new(0, false)], [])], [new(true, false, [new(0, false)])]);
    }

    private static BrepRecord WithoutSphereLabel(BrepRecord source) =>
        source with { Faces = [source.Faces[0] with { SurfaceLabel = null }] };

    private static JsonObject ReadModel(byte[] bytes) => JsonNode.Parse(bytes)!["model"]!.AsObject();

    private static JsonNode Find(JsonObject model, string table, string id) =>
        model[table]!.AsArray().Single(row => row!["id"]!.GetValue<string>() == id)!;

    private static Point3d ReadPoint(JsonNode point) =>
        new(point["x"]!.GetValue<double>(), point["y"]!.GetValue<double>(), point["z"]!.GetValue<double>());

    private static Vector3d ReadVector(JsonNode vector) =>
        new(vector["x"]!.GetValue<double>(), vector["y"]!.GetValue<double>(), vector["z"]!.GetValue<double>());

    private static Point2d ReadUv(JsonNode uv) => new(uv["u"]!.GetValue<double>(), uv["v"]!.GetValue<double>());
}
