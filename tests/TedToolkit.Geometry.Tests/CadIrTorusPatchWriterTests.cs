// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the torus in solidcore-cadir/src/write/tests.rs::a_surface_is_written_with_an_image_of_its_parameters.

using System.Text.Json.Nodes;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.CadIr;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class CadIrTorusPatchWriterTests
{
    private const string Prefix = "toolkit:torus-patch";
    private const double Major = 10;
    private const double Minor = 3;
    private static readonly FrameRecord TorusFrame = new(new(0, 0, 1), new(0, 1, 0), new(-1, 0, 0));
    private static readonly FrameRecord RotatedFrame = new(new(0, 0, 1), new(.6, .8, 0), new(-.8, .6, 0));

    /// <summary>Writes whole circular sides and retains directed UV lifts across one or two quarter spans.</summary>
    [Test]
    [Arguments(0d, 0, false, 0, 1, 0, 1)]
    [Arguments(.7, 2, false, 0, 1, 0, 1)]
    [Arguments(.7, 1, true, 0, 1, 0, 1)]
    [Arguments(.7, 0, false, 0, 2, 0, 1)]
    [Arguments(.7, 3, true, 1, 2, 0, 1)]
    [Arguments(.7, 2, false, 0, 1, 1, 2)]
    [Arguments(.7, 1, true, 1, 2, 1, 2)]
    public async Task Should_write_the_exact_carrier_in_the_shifted_tube_chart(double phase, int firstSide, bool rotated,
        int uFirst, int uQuarters, int vFirst, int vQuarters)
    {
        var frame = rotated ? RotatedFrame : TorusFrame;
        var angles = PatchAngles(uFirst, uQuarters, vFirst, vQuarters);
        var source = Patch(phase, firstSide, frame, angles);
        source.ValidateTopology(requireMatchingTrimParameters: true);
        var bytes = CadIrGeometryWriter.WriteBody(source, Prefix);
        var model = ReadModel(bytes);
        var original = ReadModel(CadIrGeometryWriter.WriteBody(WithoutTorusLabel(source), Prefix));
        var surface = model["surfaces"]!.AsArray().Single()!["geometry"]!;
        await Assert.That(surface["kind"]!.GetValue<string>()).IsEqualTo("torus");
        await Assert.That(surface["major_radius"]!.GetValue<double>()).IsEqualTo(Major);
        await Assert.That(surface["minor_radius"]!.GetValue<double>()).IsEqualTo(Minor);
        await Assert.That(ReadPoint(surface["center"]!)).IsEqualTo(new Point3d(0, 0, 1));
        await Assert.That(ReadVector(surface["axis"]!)).IsEqualTo(new Vector3d(0, 0, 1));
        await Assert.That(ReadVector(surface["ref_direction"]!)).IsEqualTo(new Vector3d(frame.XAxis.X, frame.XAxis.Y, 0));
        await Assert.That(JsonNode.DeepEquals(original["loops"], model["loops"])).IsTrue();

        var coedges = model["coedges"]!.AsArray();
        var oldCoedges = original["coedges"]!.AsArray();
        await Assert.That(coedges.Count).IsEqualTo(4);
        for (var i = 0; i < coedges.Count; i++)
        {
            var use = coedges[i]!;
            var old = oldCoedges[i]!;
            foreach (var field in new[] { "id", "owner_loop", "edge", "sense", "radial_next" })
                await Assert.That(JsonNode.DeepEquals(use[field], old[field])).IsTrue();

            var carrier = Find(model, "edges", use["edge"]!.GetValue<string>())["carrier"]!;
            var circle = Find(model, "curves", carrier["curve"]!.GetValue<string>())["geometry"]!;
            await Assert.That(circle["kind"]!.GetValue<string>()).IsEqualTo("circle");
            var link = use["pcurves"]!.AsArray().Single()!;
            var pcurve = Find(model, "pcurves", link["pcurve"]!.GetValue<string>())["geometry"]!;
            await Assert.That(pcurve["degree"]!.GetValue<int>()).IsEqualTo(1);
            var poles = pcurve["poles"]!["points"]!.AsArray();
            var first = ReadUv(poles[0]!);
            var last = ReadUv(poles[1]!);
            var ordinal = (i + firstSide) % 4;
            var alongU = (ordinal & 1) == 0;
            var start = carrier["param_range"]![0]!.GetValue<double>();
            var end = carrier["param_range"]![1]!.GetValue<double>();
            var vStart = angles.Min.Y + phase;
            var vEnd = angles.Max.Y + phase;
            await Assert.That(start).IsEqualTo(alongU ? angles.Min.X : vStart).Within(1e-13);
            await Assert.That(end).IsEqualTo(alongU ? angles.Max.X : vEnd).Within(1e-13);
            await Assert.That(first.X).IsEqualTo(ordinal == 1 ? angles.Max.X : angles.Min.X).Within(1e-13);
            await Assert.That(last.X).IsEqualTo(ordinal == 3 ? angles.Min.X : angles.Max.X).Within(1e-13);
            await Assert.That(first.Y).IsEqualTo(ordinal == 2 ? vEnd : vStart).Within(1e-13);
            await Assert.That(last.Y).IsEqualTo(ordinal == 0 ? vStart : vEnd).Within(1e-13);
            await Assert.That(link["parameter_range"]![0]!.GetValue<double>()).IsEqualTo(ordinal >= 2 ? end : start);
            await Assert.That(link["parameter_range"]![1]!.GetValue<double>()).IsEqualTo(ordinal >= 2 ? start : end);

            var center = ReadPoint(circle["center"]!);
            var x = ReadVector(circle["ref_direction"]!);
            var y = ReadVector(circle["axis"]!).Cross(x);
            var radius = circle["radius"]!.GetValue<double>();
            for (var station = 0; station <= 8; station++)
            {
                var t = station / 8d;
                var angle = double.Lerp(start, end, t);
                var point = center.Along(x, radius * Math.Cos(angle)).Along(y, radius * Math.Sin(angle));
                var uv = new Point2d(double.Lerp(first.X, last.X, t), double.Lerp(first.Y, last.Y, t));
                await Assert.That(point.OffsetFrom(TorusPoint(uv, frame)).Length).IsLessThan(1e-11);
            }
        }

        var imported = CadIrGeometryReader.ReadBodies(bytes);
        await Assert.That(imported.Failures.IsEmpty).IsTrue().Because(string.Join(" | ", imported.Failures.Select(issue => issue.Message)));
        var record = imported.Regions.Single().Record;
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((1, 4, 4));
        var face = body.Faces[0];
        await Assert.That(face.SurfaceLabel is TorusFaceLabel).IsTrue();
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
        var area = Minor * angles.Width *
            (Major * angles.Height + Minor * (Math.Sin(phase + angles.Max.Y) - Math.Sin(phase + angles.Min.Y)));
        await Assert.That(body.GetSurfaceArea(1e-7)).IsEqualTo(area).Within(2e-5);
    }

    /// <summary>Keeps the original spline net and all four spline edges when their exact torus proof fails.</summary>
    [Test]
    [Arguments(false, 1)]
    [Arguments(true, 1)]
    [Arguments(false, 2)]
    [Arguments(true, 2)]
    public async Task Should_keep_all_spline_output_when_the_net_or_one_edge_disagrees(bool edgeChanged, int uQuarters)
    {
        var source = Patch(.7, 0, angles: PatchAngles(0, uQuarters, 0, 1));
        if (edgeChanged)
        {
            var edgeIndex = uQuarters == 1 ? 1 : 0;
            var edge = source.Edges[edgeIndex];
            var curve = (SplineCurveRecord)edge.Curve;
            var index = curve.Controls.Length - 2;
            var controls = curve.Controls.SetItem(index, curve.Controls[index] with { Z = curve.Controls[index].Z + .01 });
            source = source with { Edges = source.Edges.SetItem(edgeIndex, edge with { Curve = curve with { Controls = controls } }) };
        }
        else
        {
            var face = source.Faces[0];
            var spline = face.Surface!;
            var index = spline.Controls.Length - 5;
            var controls = spline.Controls.SetItem(index, spline.Controls[index] with { Z = spline.Controls[index].Z + .01 });
            source = source with { Faces = [face with { Surface = spline with { Controls = controls } }] };
        }

        var fallback = CadIrGeometryWriter.WriteBody(WithoutTorusLabel(source), Prefix);
        var written = CadIrGeometryWriter.WriteBody(source, Prefix);
        await Assert.That(written.SequenceEqual(fallback)).IsTrue();
        var model = ReadModel(written);
        await Assert.That(model["surfaces"]![0]!["geometry"]!["kind"]!.GetValue<string>()).IsEqualTo("nurbs");
        await Assert.That(model["curves"]!.AsArray().All(curve => curve!["geometry"]!["kind"]!.GetValue<string>() == "nurbs")).IsTrue();
    }

    [Test]
    public async Task Should_keep_the_spline_when_the_wire_would_shear_the_authored_frame()
    {
        var frame = new FrameRecord(new(0, 0, 1), new(1, 0, 0), new(5e-10, 1, 0));
        var source = Patch(0, 0, frame);
        source.ValidateTopology(requireMatchingTrimParameters: true);
        var exposedCorner = source.Vertices[1].Point;
        await Assert.That(exposedCorner.X).IsEqualTo(6.5e-9).Within(1e-14);
        var fallback = CadIrGeometryWriter.WriteBody(WithoutTorusLabel(source), Prefix);
        var written = CadIrGeometryWriter.WriteBody(source, Prefix);
        await Assert.That(written.SequenceEqual(fallback)).IsTrue();
        await Assert.That(ReadModel(written)["surfaces"]![0]!["geometry"]!["kind"]!.GetValue<string>()).IsEqualTo("nurbs");
    }

    private static Bounds2d PatchAngles(int uFirst, int uQuarters, int vFirst, int vQuarters) =>
        new(uFirst * (Math.PI / 2), vFirst * (Math.PI / 2), (uFirst + uQuarters) * (Math.PI / 2), (vFirst + vQuarters) * (Math.PI / 2));

    private static BrepRecord Patch(double phase, int firstSide, FrameRecord? frame = null, Bounds2d? angles = null)
    {
        var authored = frame ?? TorusFrame;
        var label = new TorusFaceLabel(FrameConverter.ToKernel(authored), Major, Minor, phase);
        var form = SurfaceSplineForm.Create(label, angles ?? PatchAngles(0, 1, 0, 1));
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
            SurfaceLabel = new TorusSurfaceRecord(authored, Major, Minor, phase),
            ModeledDomain = new(domain.Min.X, domain.Min.Y, domain.Max.X, domain.Max.Y),
        };
        return new(BrepRecord.CurrentVersion, [.. vertices], [.. edges], [new([.. trims])], [face],
            [new([new(0, false)], [])], [new(true, false, [new(0, false)])]);
    }

    private static BrepRecord WithoutTorusLabel(BrepRecord source) =>
        source with { Faces = [source.Faces[0] with { SurfaceLabel = null }] };

    private static JsonObject ReadModel(byte[] bytes) => JsonNode.Parse(bytes)!["model"]!.AsObject();

    private static JsonNode Find(JsonObject model, string table, string id) =>
        model[table]!.AsArray().Single(row => row!["id"]!.GetValue<string>() == id)!;

    private static Point3d ReadPoint(JsonNode point) =>
        new(point["x"]!.GetValue<double>(), point["y"]!.GetValue<double>(), point["z"]!.GetValue<double>());

    private static Vector3d ReadVector(JsonNode vector) =>
        new(vector["x"]!.GetValue<double>(), vector["y"]!.GetValue<double>(), vector["z"]!.GetValue<double>());

    private static Point2d ReadUv(JsonNode uv) => new(uv["u"]!.GetValue<double>(), uv["v"]!.GetValue<double>());

    private static Point3d TorusPoint(Point2d uv, FrameRecord frame)
    {
        var radius = Major + Minor * Math.Cos(uv.Y);
        var cosine = radius * Math.Cos(uv.X);
        var sine = radius * Math.Sin(uv.X);
        return new(cosine * frame.XAxis.X + sine * frame.YAxis.X, cosine * frame.XAxis.Y + sine * frame.YAxis.Y,
            1 + Minor * Math.Sin(uv.Y));
    }
}
