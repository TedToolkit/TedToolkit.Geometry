// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// The held nets follow the historical mesh_sizing.rs probe at Rust source 3a3183ea.
// The fixed solidcore-record contract keeps the circle label separate from its held spline.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class NativeCircularWireWriterTests
{
    private const double Zone = 5e-8;

    /// <summary>Writes the labeled held spline and preserves its native chart, seams and direction through strict exchange.</summary>
    [Test]
    [Arguments(true)]
    [Arguments(false)]
    public async Task Should_write_the_native_circle_and_arc_on_their_held_clocks(bool closed)
    {
        var input = CreateCircle(closed);
        var edge = input.Edges[0];
        var held = (HomogeneousSplineCurveRecord)edge.Curve;
        var shape = (CircleRecord)edge.CurveLabel!;
        var last = closed ? 0 : 1;
        var length = closed ? 1000 * Math.PI : 2 * Math.PI;

        await CheckCircle(input, edge.End, last, length, shape);
        var bytes = BrepConverter.ToSolidCoreNative(input, preserveBoundaries: true).Encode();
        var file = SolidCoreNativeBrepFile.Decode(bytes);
        var solid = file.Solid;
        var shells = solid.GetProperty("shells");
        var edges = solid.GetProperty("edges");
        var vertices = solid.GetProperty("vertices");
        await Assert.That(file.Metadata.GetProperty("preserve_boundaries").GetBoolean()).IsTrue();
        await Assert.That(solid.GetProperty("version").GetInt32()).IsEqualTo(5);
        await Assert.That(solid.GetProperty("regions").GetArrayLength()).IsEqualTo(1);
        await Assert.That(solid.GetProperty("faces").GetArrayLength()).IsEqualTo(0);
        await Assert.That(shells.GetArrayLength()).IsEqualTo(1);
        await Assert.That(shells[0].GetProperty("kind").GetString()).IsEqualTo("wire");
        await Assert.That(shells[0].GetProperty("edges").EnumerateArray().Select(item => item.GetInt32()).SequenceEqual([0])).IsTrue();
        await Assert.That(edges.GetArrayLength()).IsEqualTo(1);
        var written = edges[0];
        await Assert.That(written.GetProperty("uses").GetArrayLength()).IsEqualTo(0);
        await Assert.That(written.GetProperty("vertices").EnumerateArray().Select(item => item.GetInt32()).SequenceEqual([0, last])).IsTrue();
        await Assert.That(written.GetProperty("interval").EnumerateArray().Select(item => item.GetDouble()).SequenceEqual([0d, edge.End])).IsTrue();
        var circle = written.GetProperty("curve");
        await Assert.That(circle.GetProperty("kind").GetString()).IsEqualTo("circle");
        await Assert.That(circle.GetProperty("radius").GetDouble()).IsEqualTo(shape.Radius);
        await Assert.That(ReadPoint(circle.GetProperty("frame").GetProperty("origin"))).IsEqualTo(shape.Center);
        var nurbs = written.GetProperty("nurbs");
        await Assert.That(nurbs.GetProperty("kind").GetString()).IsEqualTo("rational_spline");
        await Assert.That(nurbs.GetProperty("knots").EnumerateArray().Select(item => item.GetDouble()).SequenceEqual(held.Knots)).IsTrue();
        await Assert.That(nurbs.GetProperty("homogeneous").EnumerateArray().Select(ReadWeightedPoint).SequenceEqual(held.Controls)).IsTrue();
        await Assert.That(vertices.GetArrayLength()).IsEqualTo(last + 1);
        await Assert.That(vertices.EnumerateArray().Select(item => ReadPoint(item.GetProperty("point")))
            .SequenceEqual(input.Vertices.Select(vertex => vertex.Point))).IsTrue();

        var restored = BrepConverter.FromSolidCoreNative(file);
        await CheckCircle(restored, edge.End, last, length, shape);
        await Assert.That(bytes.SequenceEqual(BrepConverter.ToSolidCoreNative(restored, preserveBoundaries: true).Encode())).IsTrue();
    }

    /// <summary>Refuses inconsistent circle data, including a proper arc incorrectly assigned a single seam vertex.</summary>
    [Test]
    [Arguments("wrong-radius")]
    [Arguments("wrong-direction")]
    [Arguments("open-arc-as-seam")]
    public async Task Should_refuse_unproved_circular_wire_geometry(string defect)
    {
        var original = CreateCircle(closed: false);
        var edge = original.Edges[0];
        var shape = (CircleRecord)edge.CurveLabel!;
        var held = (HomogeneousSplineCurveRecord)edge.Curve;
        var input = defect switch
        {
            "wrong-radius" => original with { Edges = [edge with { CurveLabel = shape with { Radius = 5 } }] },
            "wrong-direction" => original with
            {
                Edges = [edge with { Curve = held with { Controls = [.. held.Controls.Reverse()] } }],
                Vertices = [original.Vertices[1], original.Vertices[0]],
            },
            "open-arc-as-seam" => original with { Edges = [edge with { EndVertex = 0 }], Vertices = [original.Vertices[0]] },
            _ => throw new ArgumentOutOfRangeException(nameof(defect)),
        };
        input.ValidateTopology(requireMatchingTrimParameters: true);

        await Assert.That(() => BrepConverter.ToSolidCoreNative(input)).Throws<NotSupportedException>()
            .WithMessageMatching("*proved open arc or one-turn seam*");
    }

    /// <summary>Keeps the established native output routes for an isolated point and a direct unit-clock line.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_preserve_the_point_and_line_dispatch(bool line)
    {
        var a = new Coordinate3(2, -3, 4);
        var b = new Coordinate3(5, 1, 4);
        var input = line
            ? Wire(new EdgeRecord(new SegmentRecord(a, b), 0, 1, 0, 1, false, null) { Tolerance = Zone }, a, b)
            : new BrepRecord(BrepRecord.CurrentVersion, [new(a, null) { Tolerance = Zone }], [], [], [], [ShellRecord.FromVertex(0)],
                [new(true, false, [new(0, false)])]) { Tolerance = Zone };

        var output = BrepConverter.ToSolidCoreNative(input);
        var solid = output.Solid;
        await Assert.That(solid.GetProperty("shells")[0].GetProperty("kind").GetString()).IsEqualTo(line ? "wire" : "vertex");
        await Assert.That(solid.GetProperty("edges").GetArrayLength()).IsEqualTo(line ? 1 : 0);
        await Assert.That(solid.GetProperty("vertices").GetArrayLength()).IsEqualTo(line ? 2 : 1);
        if (line)
        {
            var edge = solid.GetProperty("edges")[0];
            await Assert.That(edge.GetProperty("curve").GetProperty("kind").GetString()).IsEqualTo("line");
            await Assert.That(edge.TryGetProperty("nurbs", out _)).IsFalse();
        }
        var restored = BrepConverter.FromSolidCoreNative(output);
        await Assert.That(BrepConverter.ToKernel(restored, validateTopology: true).CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(output.Encode().SequenceEqual(BrepConverter.ToSolidCoreNative(restored).Encode())).IsTrue();
    }

    private static async Task CheckCircle(BrepRecord record, double end, int last, double length, CircleRecord circle)
    {
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(body.Faces.Length).IsEqualTo(0);
        await Assert.That(body.Edges.Length).IsEqualTo(1);
        await Assert.That(body.Vertices.Length).IsEqualTo(last + 1);
        await Assert.That(record.Edges[0].CurveLabel as CircleRecord).IsEqualTo(circle);
        await Assert.That(body.GetRadialEdgeUses(new(0)).IsEmpty).IsTrue();
        var edge = body.GetEdge(new(0));
        await Assert.That(edge.Interval).IsEqualTo(new ParameterInterval(0, end));
        await Assert.That(edge.EndVertex?.Index).IsEqualTo((int?)last);
        await Assert.That(body.GetEdgeLength(new(0), 1e-9)).IsEqualTo(length).Within(1e-9);
        var expectedBend = last == 0 ? new Point3d(0, 500, 0) : new Point3d(4 * Math.Sqrt(.5), 4 * Math.Sqrt(.5), 3);
        var point = edge.Curve.Evaluate(last == 0 ? 1 : .5);
        await Assert.That(point.OffsetFrom(expectedBend).Length).IsLessThanOrEqualTo(1e-12);
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
    }

    private static BrepRecord CreateCircle(bool closed)
    {
        var weight = Math.Sqrt(.5);
        if (closed)
        {
            const double r = 500;
            var q = r * weight;
            var start = new Coordinate3(r, 0, 0);
            var net = new HomogeneousSplineCurveRecord(2,
                [new(start, 1), new(new(q, q, 0), weight), new(new(0, r, 0), 1), new(new(-q, q, 0), weight),
                 new(new(-r, 0, 0), 1), new(new(-q, -q, 0), weight), new(new(0, -r, 0), 1), new(new(q, -q, 0), weight), new(start, 1)],
                [0, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 4]);
            return Wire(CircleEdge(net, default, r, 4, 0), start);
        }

        var a = new Coordinate3(4, 0, 3);
        var b = new Coordinate3(0, 4, 3);
        var held = new HomogeneousSplineCurveRecord(2,
            [new(a, 1), new(new(4 * weight, 4 * weight, 3 * weight), weight), new(b, 1)], [0, 0, 0, 1, 1, 1]);
        return Wire(CircleEdge(held, new(0, 0, 3), 4, 1, 1), a, b);
    }

    private static EdgeRecord CircleEdge(HomogeneousSplineCurveRecord form, Coordinate3 center, double radius, double end, int last) =>
        new(form, 0, end, 0, last, false, null)
        {
            CurveLabel = new CircleRecord(center, new(1, 0, 0), new(0, 1, 0), radius),
            Tolerance = Zone,
        };

    private static BrepRecord Wire(EdgeRecord edge, params Coordinate3[] points) =>
        new(BrepRecord.CurrentVersion, [.. points.Select(point => new VertexRecord(point, null) { Tolerance = Zone })],
            [edge], [], [], [new ShellRecord([], [0])], [new RegionRecord(true, false, [new(0, false)])]) { Tolerance = Zone };

    private static Coordinate3 ReadPoint(JsonElement element) => new(element[0].GetDouble(), element[1].GetDouble(), element[2].GetDouble());

    private static HomogeneousCoordinate3 ReadWeightedPoint(JsonElement element) => new(ReadPoint(element), element[3].GetDouble());
}
