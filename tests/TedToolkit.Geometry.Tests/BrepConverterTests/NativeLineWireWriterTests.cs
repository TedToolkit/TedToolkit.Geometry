// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Matches the standalone wire structure captured in material_parts.rs::add_wire.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class NativeLineWireWriterTests
{
    /// <summary>Writes a direct wire with native local bands and retains the original line parameter.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_write_a_fresh_straight_wire_with_positive_local_zones(bool zeroBody)
    {
        var a = new Coordinate3(2, -3, 4);
        var b = new Coordinate3(5, 1, 4);
        var sourceBodyZone = zeroBody ? 0 : 2.5e-8;
        var sourceStartZone = zeroBody ? 3e-8 : 1e-8;
        var expectedBodyZone = zeroBody ? 3e-8 : 2.5e-8;
        var outputStartZone = Math.Max(expectedBodyZone, sourceStartZone);
        var input = CreateWire(new SegmentRecord(a, b), a, b, 1, sourceBodyZone, 7e-8, sourceStartZone, 9e-8);

        await Assert.That(input.Edges[0].StartVertex).IsEqualTo((int?)1);
        var output = BrepConverter.ToSolidCoreNative(input, preserveBoundaries: zeroBody);
        await CheckRoundTrip(output, a, b, expectedBodyZone, 7e-8, outputStartZone, 9e-8, zeroBody);
        await Assert.That(input.Tolerance).IsEqualTo((double?)sourceBodyZone);
        await Assert.That(input.Vertices[1].Tolerance).IsEqualTo(sourceStartZone);
    }

    /// <summary>Writes the saved native line wire with its effective band and the same ordered endpoint positions.</summary>
    [Test]
    public async Task Should_reexport_the_archived_native_straight_wire()
    {
        var (wire, _) = await SolidCoreReference.ReadRecord("material_parts", "TEDTOOLKIT_MATERIAL_PARTS_REFERENCE", "wire-body");
        var input = BrepConverter.FromSolidCoreRecord(wire);
        await Assert.That(wire.GetProperty("tolerance").GetDouble()).IsEqualTo(.03125);
        await Assert.That(input.Tolerance).IsEqualTo((double?)5e-9);

        var output = BrepConverter.ToSolidCoreNative(input);
        await CheckRoundTrip(output, new(0, 0, 10), new(2, 0, 10), 5e-9, 5e-9, 5e-9, 5e-9, preserveBoundaries: false);
    }

    /// <summary>Refuses a wire without the strictly positive endpoint bands required by the native reader.</summary>
    [Test]
    public async Task Should_refuse_a_zero_body_wire_with_a_zero_endpoint_zone()
    {
        var a = new Coordinate3(2, -3, 4);
        var b = new Coordinate3(5, 1, 4);
        var input = CreateWire(new SegmentRecord(a, b), a, b, 1, 0, 7e-8, 0, 9e-8);

        await Assert.That(() => BrepConverter.ToSolidCoreNative(input)).Throws<NotSupportedException>()
            .WithMessageMatching("*intersection-band range*");
    }

    /// <summary>Preserves the authored bend, active clock, and topology of a marked exterior polyline through native exchange.</summary>
    [Test]
    [Arguments(0d, 2d, 7d)]
    [Arguments(.25, 1.75, 5.25)]
    public async Task Should_write_a_marked_open_polyline_with_its_authored_parameter_range(double start, double end,
        double length)
    {
        Coordinate3[] points = [new(2, -3, 4), new(5, -3, 4), new(5, 1, 4)];
        var first = new Coordinate3(2 + 3 * start, -3, 4);
        var last = new Coordinate3(5, -3 + 4 * (end - 1), 4);
        var input = CreateWire(new PolylineRecord([.. points]), first, last, end, 2.5e-8, 7e-8, 4e-8, 9e-8, start);

        await CheckPolylineBody(input, start, end, length);
        var bytes = BrepConverter.ToSolidCoreNative(input, preserveBoundaries: true).Encode();
        var native = SolidCoreNativeBrepFile.Decode(bytes);
        var solid = native.Solid;
        var shells = solid.GetProperty("shells");
        var edges = solid.GetProperty("edges");
        var vertices = solid.GetProperty("vertices");
        await Assert.That(solid.GetProperty("version").GetInt32()).IsEqualTo(5);
        await Assert.That(native.Metadata.GetProperty("preserve_boundaries").GetBoolean()).IsTrue();
        await Assert.That(shells.GetArrayLength()).IsEqualTo(1);
        await Assert.That(shells[0].GetProperty("kind").GetString()).IsEqualTo("wire");
        await Assert.That(shells[0].GetProperty("edges").EnumerateArray().Select(entry => entry.GetInt32()).SequenceEqual([0])).IsTrue();
        await Assert.That(edges.GetArrayLength()).IsEqualTo(1);
        await Assert.That(edges[0].GetProperty("uses").GetArrayLength()).IsEqualTo(0);
        await Assert.That(edges[0].TryGetProperty("nurbs", out _)).IsFalse();
        await Assert.That(edges[0].GetProperty("vertices").EnumerateArray().Select(entry => entry.GetInt32()).SequenceEqual([0, 1])).IsTrue();
        await Assert.That(edges[0].GetProperty("interval").EnumerateArray().Select(entry => entry.GetDouble()).SequenceEqual([start, end])).IsTrue();
        var curve = edges[0].GetProperty("curve");
        await Assert.That(curve.GetProperty("kind").GetString()).IsEqualTo("polyline");
        await Assert.That(curve.GetProperty("points").EnumerateArray().Select(ReadPoint).SequenceEqual(points)).IsTrue();
        await Assert.That(vertices.GetArrayLength()).IsEqualTo(2);
        await Assert.That(ReadPoint(vertices[0].GetProperty("point"))).IsEqualTo(first);
        await Assert.That(ReadPoint(vertices[1].GetProperty("point"))).IsEqualTo(last);
        await Assert.That(solid.GetProperty("tolerance").GetDouble()).IsEqualTo(5e-8);
        await Assert.That(edges[0].GetProperty("tolerance").GetDouble()).IsEqualTo(1.4e-7);
        await Assert.That(vertices[0].GetProperty("tolerance").GetDouble()).IsEqualTo(8e-8);
        await Assert.That(vertices[1].GetProperty("tolerance").GetDouble()).IsEqualTo(1.8e-7);

        var restored = BrepConverter.FromSolidCoreNative(native);
        await CheckPolylineBody(restored, start, end, length);
        await Assert.That(bytes.SequenceEqual(BrepConverter.ToSolidCoreNative(restored, preserveBoundaries: true).Encode())).IsTrue();
    }

    /// <summary>Counts tiny authored pieces before applying the wire length threshold.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_measure_all_polyline_pieces_at_the_minimum_length(bool tooShort)
    {
        var a = new Coordinate3(1, 0, 0);
        var b = new Coordinate3(0, 4e-16, 0);
        var tinyTail = new PolylineRecord([a, default, new(0, 1e-16, 0), new(0, 2e-16, 0), new(0, 3e-16, 0), b]);
        var firstAboveOne = Math.BitIncrement(1d);
        var expectedLength = Math.BitIncrement(firstAboveOne);
        var minimumLength = tooShort ? Math.BitIncrement(expectedLength) : firstAboveOne;
        var input = CreateWire(tinyTail, a, b, 5, .01, minimumLength + 1e-12, .01, .01);
        var body = BrepConverter.ToKernel(input, validateTopology: true);

        var check = body.CheckEdgeGeometry(new(0), checkFaceGaps: true);
        await Assert.That(check.ApproximateLength).IsEqualTo((double?)expectedLength);
        await Assert.That(check.Issues).IsEqualTo(tooShort ? BrepEdgeGeometryIssues.ShorterThanTolerance : BrepEdgeGeometryIssues.None);
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsEqualTo(!tooShort);
    }
    /// <summary>Keeps spline knot and face-boundary regularity checks for the same geometric bend.</summary>
    [Test]
    public async Task Should_keep_the_bend_finding_for_a_spline_wire_and_a_polyline_face_edge()
    {
        var a = new Coordinate3(0, 0, 0);
        var m = new Coordinate3(2, 0, 0);
        var b = new Coordinate3(2, 2, 0);
        var c = new Coordinate3(0, 2, 0);
        var spline = new SplineCurveRecord(1, [a, m, b], [0, 0, 1, 2, 2], []);
        var wire = CreateWire(spline, a, b, 2, 2.5e-8, 7e-8, 4e-8, 9e-8);
        var wireBody = BrepConverter.ToKernel(wire, validateTopology: true);
        await Assert.That(wireBody.CheckEdgeGeometry(new(0)).KnotIssue?.Kind).IsEqualTo((BSplineKnotIssueKind?)BSplineKnotIssueKind.Kink);
        await Assert.That(wireBody.CheckBrep(BrepValidationLevel.Full).IsValid).IsFalse();
        await Assert.That(() => BrepConverter.ToSolidCoreNative(wire)).Throws<NotSupportedException>()
            .WithMessageMatching("*straight segment or marked open polyline*");

        var polyline = new PolylineRecord([a, m, b]);
        var second = new SegmentRecord(b, c);
        var third = new SegmentRecord(c, a);
        var sheet = new BrepRecord(BrepRecord.CurrentVersion, [new(a, null), new(b, null), new(c, null)],
            [new(polyline, 0, 2, 0, 1, false, null), new(second, 0, 1, 1, 2, false, null), new(third, 0, 1, 2, 0, false, null)],
            [new([new(0, null, false, spline), new(1, null, false, second), new(2, null, false, third)])],
            [new(null, [0], false, null) { Plane = new PlaneSurfaceRecord(a, new(1, 0, 0), new(0, 1, 0)), ModeledDomain = new(0, 0, 2, 2) }],
            [new([new(0, false), new(0, true)], [])], [new(true, false, [new(0, false)])]);
        var sheetBody = BrepConverter.ToKernel(sheet, validateTopology: true);
        await Assert.That(sheetBody.GetRadialEdgeUses(new(0)).IsEmpty).IsFalse();
        await Assert.That(sheetBody.CheckEdgeGeometry(new(0)).KnotIssue?.Kind).IsEqualTo((BSplineKnotIssueKind?)BSplineKnotIssueKind.Kink);
        await Assert.That(sheetBody.CheckBrep(BrepValidationLevel.Full).IsValid).IsFalse();
    }

    /// <summary>Rejects a repeated adjacent carrier point even when the collapsed piece is outside the active interval.</summary>
    [Test]
    public async Task Should_refuse_a_collapsed_polyline_piece_outside_the_edge_trim()
    {
        var a = new Coordinate3(2, -3, 4);
        var m = new Coordinate3(5, -3, 4);
        var b = new Coordinate3(5, 1, 4);
        var record = CreateWire(new PolylineRecord([a, m, b]), a, b, 2, 2.5e-8, 7e-8, 4e-8, 9e-8);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        var badCarrier = new Polyline3d([new(2, -3, 4), new(2, -3, 4), new(5, -3, 4), new(5, 1, 4)]);
        var badEdge = body.GetEdge(new(0)) with { Curve = badCarrier, Interval = new(1, 3) };
        var malformed = new Brep(body.Vertices.ToArray(), [badEdge], [], [], body.Shells.ToArray(),
            body.Regions.ToArray(), body.Tolerance);

        var check = malformed.CheckEdgeGeometry(new(0));
        await Assert.That(check.Issues).IsEqualTo(BrepEdgeGeometryIssues.CoincidentSplineControls);
        await Assert.That(check.CoincidentControlSpan).IsEqualTo((ParameterInterval?)new ParameterInterval(0, 1));
        await Assert.That(malformed.CheckBrep(BrepValidationLevel.Full).IsValid).IsFalse();
        var invalidRecord = CreateWire(new PolylineRecord([a, a, m, b]), a, b, 3, 2.5e-8, 7e-8, 4e-8, 9e-8, start: 1);
        await Assert.That(() => BrepConverter.ToSolidCoreNative(invalidRecord)).Throws<ArgumentException>()
            .WithMessageMatching("*collapsed polyline segment*");
    }

    private static async Task CheckPolylineBody(BrepRecord record, double start, double end, double length)
    {
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(body.Faces.Length).IsEqualTo(0);
        await Assert.That(body.Edges.Length).IsEqualTo(1);
        await Assert.That(body.Vertices.Length).IsEqualTo(2);
        await Assert.That(body.GetRadialEdgeUses(new(0)).IsEmpty).IsTrue();
        var edge = body.GetEdge(new(0));
        await Assert.That(edge.Curve is Polyline3d).IsTrue();
        await Assert.That(edge.Interval).IsEqualTo(new ParameterInterval(start, end));
        await Assert.That(edge.Curve.Evaluate(1)).IsEqualTo(new Point3d(5, -3, 4));
        await Assert.That(edge.Curve.Evaluate(.5 * (start + 1))).IsEqualTo(new Point3d(2 + 3 * .5 * (start + 1), -3, 4));
        await Assert.That(edge.Curve.Evaluate(.5 * (1 + end))).IsEqualTo(new Point3d(5, -3 + 4 * (.5 * (1 + end) - 1), 4));
        var check = body.CheckEdgeGeometry(new(0), checkFaceGaps: true);
        await Assert.That(check.Issues).IsEqualTo(BrepEdgeGeometryIssues.None);
        await Assert.That(check.StartGap).IsEqualTo((double?)0);
        await Assert.That(check.EndGap).IsEqualTo((double?)0);
        await Assert.That(check.ApproximateLength).IsEqualTo((double?)length);
        await Assert.That(body.GetEdgeLength(new(0))).IsEqualTo(length).Within(1e-12);
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
    }

    private static BrepRecord CreateWire(CurveRecord carrier, Coordinate3 a, Coordinate3 b, double end, double bodyZone,
        double edgeZone, double startZone, double endZone, double start = 0) =>
        new(BrepRecord.CurrentVersion,
            [new VertexRecord(b, null) { Tolerance = endZone }, new VertexRecord(a, null) { Tolerance = startZone }],
            [new EdgeRecord(carrier, start, end, 1, 0, false, null) { Tolerance = edgeZone }], [], [],
            [new ShellRecord([], [0])], [new RegionRecord(true, false, [new(0, false)])]) { Tolerance = bodyZone };

    private static async Task CheckRoundTrip(SolidCoreNativeBrepFile file, Coordinate3 a, Coordinate3 b,
        double bodyZone, double edgeZone, double firstZone, double lastZone, bool preserveBoundaries)
    {
        var bytes = file.Encode();
        var decoded = SolidCoreNativeBrepFile.Decode(bytes);
        var solid = decoded.Solid;
        await Assert.That(solid.GetProperty("version").GetInt32()).IsEqualTo(5);
        await Assert.That(solid.GetProperty("tolerance").GetDouble()).IsEqualTo(2 * bodyZone);
        await Assert.That(decoded.Metadata.GetProperty("preserve_boundaries").GetBoolean()).IsEqualTo(preserveBoundaries);
        await Assert.That(decoded.MeasuredSize).IsEqualTo(0);
        var regions = solid.GetProperty("regions");
        await Assert.That(regions.GetArrayLength()).IsEqualTo(1);
        await Assert.That(regions[0].GetProperty("void").GetBoolean()).IsFalse();
        await Assert.That(regions[0].GetProperty("shells").GetArrayLength()).IsEqualTo(1);
        await Assert.That(regions[0].GetProperty("shells")[0].GetInt32()).IsEqualTo(0);
        var shells = solid.GetProperty("shells");
        await Assert.That(shells.GetArrayLength()).IsEqualTo(1);
        await Assert.That(shells[0].GetProperty("kind").GetString()).IsEqualTo("wire");
        await Assert.That(shells[0].GetProperty("edges").GetArrayLength()).IsEqualTo(1);
        await Assert.That(shells[0].GetProperty("edges")[0].GetInt32()).IsEqualTo(0);
        await Assert.That(solid.GetProperty("faces").GetArrayLength()).IsEqualTo(0);
        var edges = solid.GetProperty("edges");
        await Assert.That(edges.GetArrayLength()).IsEqualTo(1);
        var edge = edges[0];
        await Assert.That(edge.GetProperty("uses").GetArrayLength()).IsEqualTo(0);
        await Assert.That(edge.TryGetProperty("nurbs", out _)).IsFalse();
        await Assert.That(edge.GetProperty("vertices").EnumerateArray().Select(item => item.GetInt32()).SequenceEqual([0, 1])).IsTrue();
        await Assert.That(edge.GetProperty("interval").EnumerateArray().Select(item => item.GetDouble()).SequenceEqual([0d, 1d])).IsTrue();
        await Assert.That(edge.GetProperty("tolerance").GetDouble()).IsEqualTo(2 * edgeZone);
        var curve = edge.GetProperty("curve");
        await Assert.That(curve.GetProperty("kind").GetString()).IsEqualTo("line");
        await Assert.That(ReadPoint(curve.GetProperty("start"))).IsEqualTo(a);
        await Assert.That(ReadPoint(curve.GetProperty("end"))).IsEqualTo(b);
        var vertices = solid.GetProperty("vertices");
        await Assert.That(vertices.GetArrayLength()).IsEqualTo(2);
        await Assert.That(ReadPoint(vertices[0].GetProperty("point"))).IsEqualTo(a);
        await Assert.That(ReadPoint(vertices[1].GetProperty("point"))).IsEqualTo(b);
        await Assert.That(vertices[0].GetProperty("tolerance").GetDouble()).IsEqualTo(2 * firstZone);
        await Assert.That(vertices[1].GetProperty("tolerance").GetDouble()).IsEqualTo(2 * lastZone);

        var restored = BrepConverter.FromSolidCoreNative(decoded);
        restored.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(restored, validateTopology: true);
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.GetRadialEdgeUses(new(0)).Length).IsEqualTo(0);
        await Assert.That(body.Tolerance).IsEqualTo(bodyZone);
        var length = double.Hypot(double.Hypot(a.X - b.X, a.Y - b.Y), a.Z - b.Z);
        await Assert.That(body.GetEdgeLength(new(0))).IsEqualTo(length).Within(1e-12);
        var midpoint = new Point3d((a.X + b.X) * .5, (a.Y + b.Y) * .5, (a.Z + b.Z) * .5);
        await Assert.That(body.GetEdge(new(0)).Curve.Evaluate(.5)).IsEqualTo(midpoint);
        await Assert.That(bytes.SequenceEqual(BrepConverter.ToSolidCoreNative(restored, preserveBoundaries).Encode())).IsTrue();
    }

    private static Coordinate3 ReadPoint(JsonElement point) => new(point[0].GetDouble(), point[1].GetDouble(), point[2].GetDouble());
}
