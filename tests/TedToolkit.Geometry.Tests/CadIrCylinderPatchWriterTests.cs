// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Clips the radius-4 cylinder in solidcore-cadir/src/write/tests.rs to open canonical chart rectangles.

using System.Text.Json.Nodes;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.CadIr;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class CadIrCylinderPatchWriterTests
{
    private const string Prefix = "toolkit:cylinder-open-patch";
    private const double Radius = 4;
    private const double Lower = 2;
    private const double Upper = 6;
    private static readonly FrameRecord Standard = new(new(0, 0, 0), new(1, 0, 0), new(0, 1, 0));
    private static readonly FrameRecord Tipped = new(new(1, 2, 3), new(.6, .8, 0), new(0, 0, 1));

    /// <summary>Writes open cylindrical quarters and halves with two circular arcs and two straight generators.</summary>
    [Test]
    [Arguments(0, 1, 0, false)]
    [Arguments(1, 2, 2, true)]
    public async Task Should_write_bounded_circles_and_distance_rulings(int quarter, int span, int firstSide, bool tipped)
    {
        var frame = tipped ? Tipped : Standard;
        var origin = new Point3d(frame.Origin.X, frame.Origin.Y, frame.Origin.Z);
        var x = new Vector3d(frame.XAxis.X, frame.XAxis.Y, frame.XAxis.Z);
        var y = new Vector3d(frame.YAxis.X, frame.YAxis.Y, frame.YAxis.Z);
        var axis = x.Cross(y);
        var source = Patch(quarter, span, firstSide, frame);
        source.ValidateTopology(requireMatchingTrimParameters: true);
        var bytes = CadIrGeometryWriter.WriteBody(source, Prefix);
        var model = ReadModel(bytes);
        var fallback = ReadModel(CadIrGeometryWriter.WriteBody(WithoutCylinderLabel(source), Prefix));
        var surface = model["surfaces"]!.AsArray().Single()!["geometry"]!;
        await Assert.That(surface["kind"]!.GetValue<string>()).IsEqualTo("cylinder");
        await Assert.That(surface["radius"]!.GetValue<double>()).IsEqualTo(Radius);
        await Assert.That(surface["ratio"] is null && surface["half_angle"] is null).IsTrue();
        await Assert.That(ReadPoint(surface["origin"]!)).IsEqualTo(origin);
        await Assert.That(ReadVector(surface["ref_direction"]!)).IsEqualTo(x);
        await Assert.That(ReadVector(surface["axis"]!).Subtract(axis).Length).IsLessThan(1e-14);
        await Assert.That(JsonNode.DeepEquals(model["loops"], fallback["loops"])).IsTrue();

        var coedges = model["coedges"]!.AsArray();
        var originalCoedges = fallback["coedges"]!.AsArray();
        await Assert.That(coedges.Count).IsEqualTo(4);
        var uStart = quarter * (Math.PI / 2);
        var uEnd = (quarter + span) * (Math.PI / 2);
        for (var i = 0; i < coedges.Count; i++)
        {
            var use = coedges[i]!;
            foreach (var field in new[] { "id", "owner_loop", "edge", "sense", "radial_next" })
                await Assert.That(JsonNode.DeepEquals(use[field], originalCoedges[i]![field])).IsTrue();

            var ordinal = (firstSide + i) % 4;
            var alongU = (ordinal & 1) == 0;
            var high = ordinal is 1 or 2;
            var carrier = Find(model, "edges", use["edge"]!.GetValue<string>())["carrier"]!;
            var geometry = Find(model, "curves", carrier["curve"]!.GetValue<string>())["geometry"]!;
            await Assert.That(geometry["kind"]!.GetValue<string>()).IsEqualTo(alongU ? "circle" : "line");
            var start = carrier["param_range"]![0]!.GetValue<double>();
            var end = carrier["param_range"]![1]!.GetValue<double>();
            await Assert.That(start).IsEqualTo(alongU ? uStart : 0).Within(1e-13);
            await Assert.That(end).IsEqualTo(alongU ? uEnd : Upper - Lower).Within(1e-13);

            var link = use["pcurves"]!.AsArray().Single()!;
            var pcurve = Find(model, "pcurves", link["pcurve"]!.GetValue<string>())["geometry"]!;
            var poles = pcurve["poles"]!["points"]!.AsArray();
            await Assert.That(pcurve["degree"]!.GetValue<int>()).IsEqualTo(1);
            var first = ReadUv(poles[0]!);
            var last = ReadUv(poles[1]!);
            var sideU = high ? uEnd : uStart;
            var sideV = high ? Upper : Lower;
            await Assert.That(first).IsEqualTo(alongU ? new(uStart, sideV) : new(sideU, Lower));
            await Assert.That(last).IsEqualTo(alongU ? new(uEnd, sideV) : new(sideU, Upper));
            var knots = pcurve["knots"]!.AsArray().Select(value => value!.GetValue<double>());
            await Assert.That(knots.SequenceEqual(new[] { start, start, end, end })).IsTrue();
            var reversed = ordinal >= 2;
            var firstParameter = link["parameter_range"]![0]!.GetValue<double>();
            var lastParameter = link["parameter_range"]![1]!.GetValue<double>();
            await Assert.That(firstParameter).IsEqualTo(reversed ? end : start);
            await Assert.That(lastParameter).IsEqualTo(reversed ? start : end);

            for (var station = 0; station <= 8; station++)
            {
                var fraction = station / 8d;
                var parameter = double.Lerp(firstParameter, lastParameter, fraction);
                var along = reversed ? 1 - fraction : fraction;
                var u = double.Lerp(first.X, last.X, along);
                var v = double.Lerp(first.Y, last.Y, along);
                var expected = origin.Along(axis, v).Along(x, Radius * Math.Cos(u)).Along(y, Radius * Math.Sin(u));
                var modelPoint = EvaluateCarrier(geometry, alongU, parameter);
                await Assert.That(modelPoint.OffsetFrom(expected).Length).IsLessThan(1e-11);
            }
        }

        var import = CadIrGeometryReader.ReadBodies(bytes);
        await Assert.That(import.Failures.IsEmpty).IsTrue().Because(string.Join(" | ", import.Failures.Select(failure => failure.Message)));
        var record = import.Regions.Single().Record;
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((1, 4, 4));
        var face = body.Faces[0];
        await Assert.That(face.SurfaceLabel is CylinderFaceLabel).IsTrue();
        await Assert.That(body.GetSurfaceArea(1e-7)).IsEqualTo(Radius * (Upper - Lower) * (uEnd - uStart)).Within(2e-5);
        var loop = face.Loops[0];
        for (var i = 0; i < 4; i++)
        {
            var trim = body.GetLoopTrim(new(new(0), false), loop, i);
            var guide = trim.UvCurve!;
            var edgeId = trim.Edge!.Value;
            var edge = body.GetEdge(edgeId);
            await Assert.That(body.GetRadialEdgeUses(edgeId).Length).IsEqualTo(1);
            for (var station = 0; station <= 8; station++)
            {
                var fraction = trim.IsReversed ? 1 - station / 8d : station / 8d;
                var uv = guide.Evaluate(double.Lerp(guide.DomainStart, guide.DomainEnd, fraction));
                var modelPoint = edge.Curve.Evaluate(edge.Interval.Evaluate(fraction));
                await Assert.That(face.Surface.Evaluate(uv.X, uv.Y).OffsetFrom(modelPoint).Length).IsLessThan(Brep.DefaultTolerance);
            }
        }
    }

    /// <summary>Keeps the original spline carriers when the net or the second quarter of a rim fails the proof.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_keep_the_complete_spline_output_after_a_control_moves(bool edgeChanged)
    {
        var source = Patch(1, 2, 2, Tipped);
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
            var controls = spline.Controls.SetItem(4, spline.Controls[4] with { Z = spline.Controls[4].Z + .01 });
            source = source with { Faces = [face with { Surface = spline with { Controls = controls } }] };
        }

        var written = CadIrGeometryWriter.WriteBody(source, Prefix);
        var fallback = CadIrGeometryWriter.WriteBody(WithoutCylinderLabel(source), Prefix);
        await Assert.That(written.SequenceEqual(fallback)).IsTrue();
        var model = ReadModel(written);
        await Assert.That(model["surfaces"]!.AsArray().Single()!["geometry"]!["kind"]!.GetValue<string>()).IsEqualTo("nurbs");
        await Assert.That(model["curves"]!.AsArray().All(curve => curve!["geometry"]!["kind"]!.GetValue<string>() == "nurbs")).IsTrue();
    }

    private static BrepRecord Patch(int quarter, int span, int firstSide, FrameRecord frame)
    {
        var uStart = quarter * (Math.PI / 2);
        var uEnd = (quarter + span) * (Math.PI / 2);
        var form = SurfaceSplineForm.Create(new CylinderFaceLabel(FrameConverter.ToKernel(frame), Radius), new(uStart, Lower, uEnd, Upper));
        var spline = form.Spline;
        var domain = form.ModeledDomain;
        Point2d[] corners = [domain.Min, new(domain.Max.X, domain.Min.Y), domain.Max, new(domain.Min.X, domain.Max.Y)];
        var vertices = corners.Select(uv => spline.Evaluate(uv.X, uv.Y)).Select(point => new VertexRecord(new(point.X, point.Y, point.Z), null));
        var sides = new[]
        {
            (form.CreateIsoTrimAtV(domain.Min.Y), Start: 0, End: 1),
            (form.CreateIsoTrimAtU(domain.Max.X), Start: 1, End: 2),
            (form.CreateIsoTrimAtV(domain.Max.Y), Start: 3, End: 2),
            (form.CreateIsoTrimAtU(domain.Min.X), Start: 0, End: 3),
        };
        var edges = sides.Select(side => new EdgeRecord(BrepConverter.WriteCurve(side.Item1.Curve),
            side.Item1.Curve.DomainStart, side.Item1.Curve.DomainEnd, side.Start, side.End, false, null));
        var trims = Enumerable.Range(0, 4).Select(index => (firstSide + index) % 4)
            .Select(index => new TrimRecord(index, null, index >= 2, UvCurveConverter.ToRecord(sides[index].Item1.Trim)));
        var face = new FaceRecord(SurfaceConverter.WriteSpline(spline), [0], false, null)
        {
            SurfaceLabel = new CylinderSurfaceRecord(frame, Radius),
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

    private static BrepRecord WithoutCylinderLabel(BrepRecord source) =>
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
