// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the historical version-four ellipse-body and its authored rational quarter ellipse.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class NativeEllipticalWireWriterTests
{
    /// <summary>Writes the captured ellipse label, directed unit interval and complete native homogeneous form.</summary>
    [Test]
    public async Task Should_write_the_historical_open_ellipse_on_its_held_clock()
    {
        var (source, raw, midpoint) = await ReadArchive();

        var saved = await CheckRoundTrip(source, midpoint, preserveBoundaries: true);

        var before = raw.GetProperty("edges")[0];
        foreach (var field in new[] { "curve", "nurbs", "interval", "vertices", "uses" })
            await Assert.That(JsonElement.DeepEquals(before.GetProperty(field), saved.GetProperty(field))).IsTrue().Because(field);
    }

    /// <summary>Keeps the placed ellipse and its same intrinsic witness on a nonunit serialized parameter interval.</summary>
    [Test]
    public async Task Should_preserve_placed_axes_and_a_nonunit_elliptical_wire_clock()
    {
        var (source, _, midpoint) = await ReadArchive();
        var edge = source.Edges[0];
        var held = (HomogeneousSplineCurveRecord)edge.Curve;
        var ellipse = (EllipseRecord)edge.CurveLabel!;
        const double x = 3, y = -2, z = 5;
        const double start = 2, end = 5;
        var placed = source with
        {
            Vertices = [.. source.Vertices.Select(vertex => vertex with
            {
                Point = new(x + vertex.Point.Z, y + vertex.Point.X, z + vertex.Point.Y),
            })],
            Edges = [edge with
            {
                Start = start, End = end,
                Curve = held with
                {
                    Knots = [.. held.Knots.Select(t => double.Lerp(start, end, t))],
                    Controls = [.. held.Controls.Select(control => new HomogeneousCoordinate3(
                        new(x * control.Weight + control.Numerator.Z, y * control.Weight + control.Numerator.X,
                            z * control.Weight + control.Numerator.Y), control.Weight))],
                },
                CurveLabel = ellipse with { Center = new(x, y, z), XAxis = new(0, 1, 0), YAxis = new(0, 0, 1) },
            }],
        };

        var saved = await CheckRoundTrip(placed, new Point3d(x + midpoint.Z, y + midpoint.X, z + midpoint.Y), preserveBoundaries: false);

        await Assert.That(saved.GetProperty("interval").EnumerateArray().Select(value => value.GetDouble()).SequenceEqual([start, end])).IsTrue();
    }

    /// <summary>Refuses an off-locus label, a reversed held conic or a clipped interval outside the supported complete span.</summary>
    [Test]
    [Arguments("radius")]
    [Arguments("direction")]
    [Arguments("clipped span")]
    public async Task Should_refuse_an_unproved_elliptical_wire(string defect)
    {
        var (record, _, _) = await ReadArchive();
        var edge = record.Edges[0];
        var held = (HomogeneousSplineCurveRecord)edge.Curve;
        var ellipse = (EllipseRecord)edge.CurveLabel!;
        BrepRecord changed;
        switch (defect)
        {
            case "radius":
                changed = record with { Edges = [edge with { CurveLabel = ellipse with { YRadius = 1.75 } }] };
                break;
            case "direction":
                changed = record with
                {
                    Edges = [edge with { Curve = held with { Controls = [.. held.Controls.Reverse()] } }],
                    Vertices = [.. record.Vertices.Reverse()],
                };
                break;
            default:
                var body = BrepConverter.ToKernel(record, validateTopology: true);
                const double at = .75;
                var p = body.GetEdge(new(0)).Curve.Evaluate(at);
                changed = record with
                {
                    Edges = [edge with { End = at }],
                    Vertices = [record.Vertices[0], record.Vertices[1] with { Point = new(p.X, p.Y, p.Z) }],
                };
                break;
        }
        changed.ValidateTopology(requireMatchingTrimParameters: true);
        var snapshot = JsonSerializer.Serialize(changed);

        await Assert.That(() => BrepConverter.ToSolidCoreNative(changed)).Throws<NotSupportedException>();

        await Assert.That(JsonSerializer.Serialize(changed)).IsEqualTo(snapshot);
    }

    private static async Task<(BrepRecord Source, JsonElement Raw, Point3d Midpoint)> ReadArchive()
    {
        var (native, observations) = await SolidCoreReference.ReadRecord("native_geometry_import",
            "TEDTOOLKIT_NATIVE_GEOMETRY_IMPORT_REFERENCE", "ellipse-body");
        var mid = observations["ellipse"];
        return (BrepConverter.FromSolidCoreRecord(native), native, new(mid[0], mid[1], mid[2]));
    }

    private static async Task<JsonElement> CheckRoundTrip(BrepRecord source, Point3d midpoint, bool preserveBoundaries)
    {
        source.ValidateTopology(requireMatchingTrimParameters: true);
        var bytes = BrepConverter.ToSolidCoreNative(source, preserveBoundaries).Encode();
        var file = SolidCoreNativeBrepFile.Decode(bytes);
        var record = BrepConverter.FromSolidCoreNative(file);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        var report = body.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(report.IsValid).IsTrue().Because(string.Join(" | ", report.Findings));
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((0, 1, 2));
        await Assert.That(record.Shells[0].WireEdges.SequenceEqual([0])).IsTrue();
        await Assert.That(body.GetRadialEdgeUses(new(0)).IsEmpty).IsTrue();
        await Assert.That(file.Metadata.GetProperty("preserve_boundaries").GetBoolean()).IsEqualTo(preserveBoundaries);
        var expected = source.Edges[0];
        var restored = record.Edges[0];
        await Assert.That(restored.CurveLabel).IsEqualTo(expected.CurveLabel);
        await Assert.That((restored.StartVertex, restored.EndVertex, restored.Start, restored.End))
            .IsEqualTo((expected.StartVertex, expected.EndVertex, expected.Start, expected.End));
        var a = (HomogeneousSplineCurveRecord)expected.Curve;
        var b = (HomogeneousSplineCurveRecord)restored.Curve;
        await Assert.That(b.Knots.SequenceEqual(a.Knots) && b.Controls.SequenceEqual(a.Controls)).IsTrue();
        var edge = body.GetEdge(new(0));
        await Assert.That(edge.Curve.Evaluate(edge.Interval.Midpoint).OffsetFrom(midpoint).Length).IsLessThan(1e-12);
        await Assert.That(body.GetEdgeLength(new(0), 1e-9)).IsEqualTo(3.9663598973226484).Within(1e-8);
        await Assert.That(bytes.SequenceEqual(BrepConverter.ToSolidCoreNative(record, preserveBoundaries).Encode())).IsTrue();
        return file.Solid.GetProperty("edges")[0];
    }
}
