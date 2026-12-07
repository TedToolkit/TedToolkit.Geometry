// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-cadir/src/write/tests.rs::the_kernels_primitives_are_written_on_their_exact_surfaces.

using System.Text.Json.Nodes;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.CadIr;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class CadIrWholeTorusWriterTests
{
    private const string Prefix = "toolkit:whole-torus";
    private const double Major = 10;
    private const double Minor = 3;

    /// <summary>Writes one ring torus and two circles while retaining opposite seam uses in all four angular sides.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_write_a_closed_ring_torus_with_four_distinct_parameter_sides(bool placed)
    {
        var frame = MakeFrame(placed);
        var source = BrepConverter.ToRecord(BrepPrimitives.CreateTorus(frame, Major, Minor));
        if (placed)
        {
            var trims = source.Loops[0].Trims;
            source = source with { Loops = [source.Loops[0] with { Trims = [trims[3], trims[0], trims[1], trims[2]] }] };
        }
        var bytes = CadIrGeometryWriter.WriteBody(source, Prefix);
        var model = ReadModel(bytes);
        var original = ReadModel(CadIrGeometryWriter.WriteBody(WithoutTorusLabel(source), Prefix));
        var surface = model["surfaces"]!.AsArray().Single()!["geometry"]!;
        await Assert.That(surface["kind"]!.GetValue<string>()).IsEqualTo("torus");
        await Assert.That(surface["major_radius"]!.GetValue<double>()).IsEqualTo(Major);
        await Assert.That(surface["minor_radius"]!.GetValue<double>()).IsEqualTo(Minor);
        await Assert.That(ReadPoint(surface["center"]!)).IsEqualTo(frame.Origin);
        await Assert.That(ReadVector(surface["axis"]!)).IsEqualTo(frame.ZAxis);
        await Assert.That(ReadVector(surface["ref_direction"]!)).IsEqualTo(frame.XAxis);
        await Assert.That(JsonNode.DeepEquals(original["loops"], model["loops"])).IsTrue();

        var coedges = model["coedges"]!.AsArray();
        var edges = model["edges"]!.AsArray();
        await Assert.That(coedges.Count).IsEqualTo(4);
        await Assert.That(edges.Count).IsEqualTo(2);
        await Assert.That(model["vertices"]!.AsArray().Count).IsEqualTo(1);
        var angularSides = new HashSet<(Point2d Start, Point2d End)>();
        foreach (var use in coedges)
        {
            var coedge = use!;
            var id = coedge["id"]!.GetValue<string>();
            var previous = Find(original, "coedges", id);
            foreach (var field in new[] { "owner_loop", "edge", "sense", "radial_next" })
                await Assert.That(JsonNode.DeepEquals(previous[field], coedge[field])).IsTrue();

            var edge = Find(model, "edges", coedge["edge"]!.GetValue<string>());
            await Assert.That(edge["start"]!.GetValue<string>()).IsEqualTo(edge["end"]!.GetValue<string>());
            var carrier = edge["carrier"]!;
            await Assert.That(Numbers(carrier["param_range"]!).SequenceEqual(new[] { 0d, Math.Tau })).IsTrue();
            var circle = Find(model, "curves", carrier["curve"]!.GetValue<string>())["geometry"]!;
            await Assert.That(circle["kind"]!.GetValue<string>()).IsEqualTo("circle");
            var link = coedge["pcurves"]!.AsArray().Single()!;
            var reverse = coedge["sense"]!.GetValue<string>() == "reversed";
            await Assert.That(Numbers(link["parameter_range"]!).SequenceEqual(reverse ? new[] { Math.Tau, 0d } : new[] { 0d, Math.Tau })).IsTrue();
            var pcurve = Find(model, "pcurves", link["pcurve"]!.GetValue<string>())["geometry"]!;
            await Assert.That(pcurve["degree"]!.GetValue<int>()).IsEqualTo(1);
            await Assert.That(Numbers(pcurve["knots"]!).SequenceEqual(new[] { 0d, 0d, Math.Tau, Math.Tau })).IsTrue();
            var poles = pcurve["poles"]!["points"]!.AsArray();
            var start = ReadUv(poles[0]!);
            var end = ReadUv(poles[1]!);
            await Assert.That(angularSides.Add((start, end))).IsTrue();
            var center = ReadPoint(circle["center"]!);
            var x = ReadVector(circle["ref_direction"]!);
            var y = ReadVector(circle["axis"]!).Cross(x);
            var radius = circle["radius"]!.GetValue<double>();
            for (var station = 0; station <= 8; station++)
            {
                var fraction = station / 8d;
                var parameter = Math.Tau * fraction;
                var spatial = center.Along(x, radius * Math.Cos(parameter)).Along(y, radius * Math.Sin(parameter));
                var angular = new Point2d(double.Lerp(start.X, end.X, fraction), double.Lerp(start.Y, end.Y, fraction));
                await Assert.That(spatial.OffsetFrom(TorusPoint(angular, frame)).Length).IsLessThan(1e-10);
            }
        }
        Point2d lowerLeft = new(0, 0), lowerRight = new(Math.Tau, 0), upperLeft = new(0, Math.Tau), upperRight = new(Math.Tau, Math.Tau);
        await Assert.That(angularSides.SetEquals([(lowerLeft, lowerRight), (lowerRight, upperRight),
            (upperLeft, upperRight), (lowerLeft, upperLeft)])).IsTrue();

        var read = CadIrGeometryReader.ReadBodies(bytes);
        await Assert.That(read.Failures.IsEmpty).IsTrue().Because(string.Join(" | ", read.Failures.Select(issue => issue.Message)));
        var restored = read.Regions.Single().Record;
        restored.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(restored, validateTopology: true);
        await Assert.That(restored.Faces[0].SurfaceLabel is TorusSurfaceRecord).IsTrue();
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((1, 2, 1));
        await Assert.That(body.IsManifoldSolid).IsTrue();
        for (var index = 0; index < body.Edges.Length; index++)
            await Assert.That(body.GetRadialEdgeUses(new(index)).Length).IsEqualTo(2);
        await Assert.That(body.GetSurfaceArea(1e-7)).IsEqualTo(4 * Math.PI * Math.PI * Major * Minor).Within(1e-5);
        await Assert.That(body.GetVolume(1e-7)).IsEqualTo(2 * Math.PI * Math.PI * Major * Minor * Minor).Within(1e-5);
    }

    /// <summary>Keeps the original spline output when a torus label disagrees with the support or a seam occurrence.</summary>
    [Test]
    [Arguments("face-geometry")]
    [Arguments("edge-geometry")]
    [Arguments("upper-trim")]
    public async Task Should_leave_the_original_document_when_the_analytic_torus_cannot_be_proved(string changed)
    {
        var source = BrepConverter.ToRecord(BrepPrimitives.CreateTorus(Frame3d.Identity, Major, Minor));
        var face = source.Faces[0];
        var support = face.Surface!;
        var edge = source.Edges[0];
        var curve = (SplineCurveRecord)edge.Curve;
        var loop = source.Loops[0];
        var trim = loop.Trims[2];
        source = changed switch
        {
            "face-geometry" => source with { Faces = [face with { Surface = support with
            {
                Controls = support.Controls.SetItem(40, ChangeZ(support.Controls[40])),
            } }] },
            "edge-geometry" => source with { Edges = source.Edges.SetItem(0, edge with { Curve = curve with
            {
                Controls = curve.Controls.SetItem(3, ChangeZ(curve.Controls[3])),
            } }) },
            _ => source with { Loops = [loop with { Trims = loop.Trims.SetItem(2, trim with
            {
                ParameterCurve = new SegmentRecord(new(0, .999999, 0), new(1, 1, 0)),
            }) }] },
        };
        var plain = CadIrGeometryWriter.WriteBody(WithoutTorusLabel(source), Prefix);
        var labeled = CadIrGeometryWriter.WriteBody(source, Prefix);
        await Assert.That(labeled.SequenceEqual(plain)).IsTrue();
        var model = ReadModel(labeled);
        await Assert.That(model["surfaces"]![0]!["geometry"]!["kind"]!.GetValue<string>()).IsEqualTo("nurbs");
        await Assert.That(model["curves"]!.AsArray().All(curve => curve!["geometry"]!["kind"]!.GetValue<string>() == "nurbs")).IsTrue();
    }

    /// <summary>Retains the spline carriers when world rounding hides a seam gap beyond the analytic reach.</summary>
    [Test]
    public async Task Should_keep_the_spline_when_world_rounding_hides_a_vertex_gap()
    {
        var translation = Math.ScaleB(1, 24);
        var hiddenGap = 3 * Math.ScaleB(1, -31);
        var minor = Minor + hiddenGap;
        var frame = Frame3d.Identity.Translate(new(translation, 0, 0));
        var source = BrepConverter.ToRecord(BrepPrimitives.CreateTorus(frame, Major, minor));
        var offset = source.Vertices.Single().Point.X - translation;
        await Assert.That(offset).IsEqualTo(13);
        await Assert.That(Major + minor - offset).IsEqualTo(hiddenGap);
        await Assert.That(hiddenGap).IsGreaterThan(1e-9);

        var expected = CadIrGeometryWriter.WriteBody(WithoutTorusLabel(source), Prefix);
        var written = CadIrGeometryWriter.WriteBody(source, Prefix);
        await Assert.That(written.SequenceEqual(expected)).IsTrue();
        var read = CadIrGeometryReader.ReadBodies(written);
        await Assert.That(read.Failures.IsEmpty).IsTrue();
        var restored = read.Regions.Single().Record;
        restored.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(BrepConverter.ToKernel(restored, validateTopology: true).IsManifoldSolid).IsTrue();
    }

    private static Frame3d MakeFrame(bool placed) => placed ?
        Frame3d.TryCreate(new(2, -3, 5), new(.6, .8, 0), new(0, 0, 1), out var frame) ? frame :
            throw new InvalidOperationException("The torus test frame is invalid.") : Frame3d.Identity;

    private static BrepRecord WithoutTorusLabel(BrepRecord source) =>
        source with { Faces = [source.Faces[0] with { SurfaceLabel = null }] };

    private static Coordinate3 ChangeZ(Coordinate3 point) => new(point.X, point.Y, point.Z + .001);

    private static JsonObject ReadModel(byte[] bytes) => JsonNode.Parse(bytes)!["model"]!.AsObject();

    private static JsonNode Find(JsonObject model, string table, string id) =>
        model[table]!.AsArray().Single(row => row!["id"]!.GetValue<string>() == id)!;

    private static IEnumerable<double> Numbers(JsonNode array) => array.AsArray().Select(node => node!.GetValue<double>());

    private static Point3d ReadPoint(JsonNode point) =>
        new(point["x"]!.GetValue<double>(), point["y"]!.GetValue<double>(), point["z"]!.GetValue<double>());

    private static Vector3d ReadVector(JsonNode point) =>
        new(point["x"]!.GetValue<double>(), point["y"]!.GetValue<double>(), point["z"]!.GetValue<double>());

    private static Point2d ReadUv(JsonNode point) => new(point["u"]!.GetValue<double>(), point["v"]!.GetValue<double>());

    private static Point3d TorusPoint(Point2d uv, Frame3d frame)
    {
        var r = Major + Minor * Math.Cos(uv.Y);
        return frame.Origin.Along(frame.XAxis, r * Math.Cos(uv.X)).Along(frame.YAxis, r * Math.Sin(uv.X))
            .Along(frame.ZAxis, Minor * Math.Sin(uv.Y));
    }
}
