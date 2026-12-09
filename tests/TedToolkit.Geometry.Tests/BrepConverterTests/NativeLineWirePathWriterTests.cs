// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the connected wire in shell_connectivity.rs::wire_shell and native Record first appearance.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class NativeLineWirePathWriterTests
{
    private const double PositiveZone = 3e-8;

    /// <summary>Preserves member order, directed unit clocks, and the shared vertex on a two-segment bend.</summary>
    [Test]
    [Arguments(false, false)]
    [Arguments(true, true)]
    public async Task Should_write_a_connected_bend_in_authored_member_order(bool reverseSecond, bool zeroBodyZone)
    {
        var a = new Coordinate3(-1, 2, 3);
        var b = new Coordinate3(2, 2, 3);
        var c = new Coordinate3(2, 6, 3);
        VertexRecord[] points =
        [
            new(b, null) { Tolerance = zeroBodyZone ? 7e-8 : 1e-8 },
            new(a, null) { Tolerance = 5e-8 },
            new(c, null) { Tolerance = 9e-8 },
        ];
        var first = new EdgeRecord(new SegmentRecord(a, b), 0, 1, 1, 0, false, null) { Tolerance = 6e-8 };
        var second = reverseSecond
            ? new EdgeRecord(new SegmentRecord(c, b), 0, 1, 2, 0, false, null) { Tolerance = 4e-8 }
            : new EdgeRecord(new SegmentRecord(b, c), 0, 1, 0, 2, false, null) { Tolerance = 4e-8 };
        var record = CreateWire(points, [first, second], [1, 0], zeroBodyZone ? 0 : PositiveZone);
        var original = JsonSerializer.Serialize(record);
        var expectedBodyZone = zeroBodyZone ? 4e-8 : PositiveZone;
        var expectedVertexZones = reverseSecond ? new[] { 9e-8, 7e-8, 5e-8 } : new[] { PositiveZone, 9e-8, 5e-8 };
        Coordinate3[] expectedPoints = reverseSecond ? [c, b, a] : [b, c, a];
        var shared = reverseSecond ? 1 : 0;

        record.ValidateTopology(requireMatchingTrimParameters: true);
        var source = BrepConverter.ToKernel(record, validateTopology: true).WithTolerance(expectedBodyZone);
        await Assert.That(source.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        var bytes = BrepConverter.ToSolidCoreNative(record, preserveBoundaries: true).Encode();
        var native = SolidCoreNativeBrepFile.Decode(bytes);
        var solid = native.Solid;
        var shells = solid.GetProperty("shells");
        var edges = solid.GetProperty("edges");
        var vertices = solid.GetProperty("vertices");
        await Assert.That(native.Metadata.GetProperty("preserve_boundaries").GetBoolean()).IsTrue();
        await Assert.That(solid.GetProperty("version").GetInt32()).IsEqualTo(5);
        await Assert.That(solid.GetProperty("tolerance").GetDouble()).IsEqualTo(2 * expectedBodyZone);
        await Assert.That(solid.GetProperty("regions").GetArrayLength()).IsEqualTo(1);
        await Assert.That(solid.GetProperty("faces").GetArrayLength()).IsEqualTo(0);
        await Assert.That(shells.GetArrayLength()).IsEqualTo(1);
        await Assert.That(shells[0].GetProperty("kind").GetString()).IsEqualTo("wire");
        await Assert.That(ReadInts(shells[0].GetProperty("edges")).SequenceEqual([0, 1])).IsTrue();
        await Assert.That(edges.GetArrayLength()).IsEqualTo(2);
        await Assert.That(vertices.EnumerateArray().Select(item => ReadPoint(item.GetProperty("point")))
            .SequenceEqual(expectedPoints)).IsTrue();
        await Assert.That(vertices.EnumerateArray().Select(item => item.GetProperty("tolerance").GetDouble())
            .SequenceEqual(expectedVertexZones.Select(zone => 2 * zone))).IsTrue();
        await CheckLine(edges[0], 0, 1, expectedPoints[0], expectedPoints[1], 4e-8);
        await CheckLine(edges[1], 2, shared, a, b, 6e-8);

        var restored = BrepConverter.FromSolidCoreNative(native);
        restored.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(restored, validateTopology: true);
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.GetRadialEdgeUses(new(0)).IsEmpty).IsTrue();
        await Assert.That(body.GetRadialEdgeUses(new(1)).IsEmpty).IsTrue();
        await Assert.That(body.GetEdgeLength(new(0))).IsEqualTo(4d);
        await Assert.That(body.GetEdgeLength(new(1))).IsEqualTo(3d);
        await Assert.That(bytes.SequenceEqual(BrepConverter.ToSolidCoreNative(restored, preserveBoundaries: true).Encode())).IsTrue();
        await Assert.That(JsonSerializer.Serialize(record)).IsEqualTo(original);
    }

    /// <summary>Preserves a closed noncollinear wire without adding a face or reversing any authored member.</summary>
    [Test]
    public async Task Should_write_a_natural_triangle_cycle_in_authored_member_order()
    {
        var a = new Coordinate3(-1, 2, 3);
        var b = new Coordinate3(2, 2, 3);
        var c = new Coordinate3(2, 6, 5);
        VertexRecord[] points = [new(a, null), new(b, null), new(c, null)];
        EdgeRecord[] edges =
        [
            new(new SegmentRecord(a, b), 0, 1, 0, 1, false, null) { Tolerance = 4e-8 },
            new(new SegmentRecord(c, a), 0, 1, 2, 0, false, null) { Tolerance = 5e-8 },
            new(new SegmentRecord(c, b), 0, 1, 2, 1, false, null) { Tolerance = 6e-8 },
        ];
        var source = CreateWire(points, edges, [2, 0, 1], PositiveZone);
        var before = JsonSerializer.Serialize(source);
        var original = BrepConverter.ToKernel(source, validateTopology: true);
        await Assert.That(original.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();

        var bytes = BrepConverter.ToSolidCoreNative(source, preserveBoundaries: true).Encode();
        var native = SolidCoreNativeBrepFile.Decode(bytes);
        var shell = native.Solid.GetProperty("shells").EnumerateArray().Single();
        var stored = native.Solid.GetProperty("edges");
        await Assert.That(shell.GetProperty("kind").GetString()).IsEqualTo("wire");
        await Assert.That(ReadInts(shell.GetProperty("edges")).SequenceEqual([0, 1, 2])).IsTrue();
        await CheckLine(stored[0], 0, 1, c, b, 6e-8);
        await CheckLine(stored[1], 2, 1, a, b, 4e-8);
        await CheckLine(stored[2], 0, 2, c, a, 5e-8);

        var restored = BrepConverter.FromSolidCoreNative(native);
        restored.ValidateTopology(requireMatchingTrimParameters: true);
        var wire = BrepConverter.ToKernel(restored, validateTopology: true);
        await Assert.That((wire.Faces.Length, wire.Edges.Length, wire.Vertices.Length)).IsEqualTo((0, 3, 3));
        await Assert.That(wire.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(wire.GetEdgeLength(new(0))).IsEqualTo(Math.Sqrt(20)).Within(1e-12);
        await Assert.That(wire.GetEdgeLength(new(1))).IsEqualTo(3d);
        await Assert.That(wire.GetEdgeLength(new(2))).IsEqualTo(Math.Sqrt(29)).Within(1e-12);
        for (var i = 0; i < wire.Edges.Length; i++)
            await Assert.That(wire.GetRadialEdgeUses(new(i)).IsEmpty).IsTrue();
        await Assert.That(bytes.SequenceEqual(BrepConverter.ToSolidCoreNative(restored, preserveBoundaries: true).Encode())).IsTrue();
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(before);
    }

    /// <summary>Refuses other wire graphs, overlapping cycles and non-line carriers.</summary>
    [Test]
    [Arguments("branch")]
    [Arguments("disconnected-path-and-cycle")]
    [Arguments("collinear-cycle")]
    [Arguments("crossing-cycle")]
    [Arguments("spline-carrier")]
    [Arguments("ray-reversal-hint")]
    public async Task Should_refuse_other_wire_graphs_and_unrepresented_geometry(string defect)
    {
        Coordinate3[] points = defect switch
        {
            "branch" => [new(0, 0, 0), new(0, 2, 0), new(2, 0, 0), new(0, 0, 2)],
            "disconnected-path-and-cycle" => [new(0, 0, 0), new(2, 0, 0), new(8, 0, 0), new(10, 0, 0), new(8, 2, 0)],
            "collinear-cycle" => [new(0, 0, 0), new(2, 0, 0), new(4, 0, 0)],
            "crossing-cycle" => [new(0, 0, 0), new(2, 2, 0), new(2, 0, 0), new(0, 2, 0)],
            _ => [new(0, 0, 0), new(2, 0, 0), new(2, 2, 0)],
        };
        (int Start, int End)[] links = defect switch
        {
            "branch" => [(0, 1), (0, 2), (0, 3)],
            "disconnected-path-and-cycle" => [(0, 1), (2, 3), (3, 4), (4, 2)],
            "collinear-cycle" => [(0, 1), (1, 2), (2, 0)],
            "crossing-cycle" => [(0, 1), (1, 2), (2, 3), (3, 0)],
            _ => [(0, 1), (1, 2)],
        };
        var edges = links.Select(link => new EdgeRecord(new SegmentRecord(points[link.Start], points[link.End]),
            0, 1, link.Start, link.End, false, null)).ToArray();
        if (defect == "spline-carrier")
            edges[1] = edges[1] with { Curve = new SplineCurveRecord(1, [points[1], points[2]], [0, 0, 1, 1], []) };
        if (defect == "ray-reversal-hint")
            edges[1] = edges[1] with { IsRayTraversalReversed = true };
        var record = CreateWire(points.Select(point => new VertexRecord(point, null)).ToArray(), edges,
            Enumerable.Range(0, edges.Length).ToArray(), PositiveZone);
        record.ValidateTopology(requireMatchingTrimParameters: true);

        await Assert.That(() => BrepConverter.ToSolidCoreNative(record)).Throws<NotSupportedException>()
            .WithMessageMatching("*connected open path*");
    }

    private static async Task CheckLine(JsonElement edge, int first, int last, Coordinate3 start, Coordinate3 end, double zone)
    {
        var curve = edge.GetProperty("curve");
        await Assert.That(curve.GetProperty("kind").GetString()).IsEqualTo("line");
        await Assert.That(ReadPoint(curve.GetProperty("start"))).IsEqualTo(start);
        await Assert.That(ReadPoint(curve.GetProperty("end"))).IsEqualTo(end);
        await Assert.That(edge.TryGetProperty("nurbs", out _)).IsFalse();
        await Assert.That(edge.GetProperty("uses").GetArrayLength()).IsEqualTo(0);
        await Assert.That(ReadInts(edge.GetProperty("vertices")).SequenceEqual([first, last])).IsTrue();
        await Assert.That(edge.GetProperty("interval").EnumerateArray().Select(item => item.GetDouble()).SequenceEqual([0d, 1d])).IsTrue();
        await Assert.That(edge.GetProperty("tolerance").GetDouble()).IsEqualTo(2 * zone);
    }

    private static BrepRecord CreateWire(VertexRecord[] vertices, EdgeRecord[] edges, int[] members, double bodyZone) =>
        new(BrepRecord.CurrentVersion, [.. vertices], [.. edges], [], [], [new ShellRecord([], [.. members])],
            [new RegionRecord(true, false, [new(0, false)])]) { Tolerance = bodyZone };

    private static IEnumerable<int> ReadInts(JsonElement array) => array.EnumerateArray().Select(item => item.GetInt32());

    private static Coordinate3 ReadPoint(JsonElement array) => new(array[0].GetDouble(), array[1].GetDouble(), array[2].GetDouble());
}
