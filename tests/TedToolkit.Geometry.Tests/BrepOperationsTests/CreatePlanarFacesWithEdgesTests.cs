// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Exercises the edge-source correspondence of primitive_creation/p3/access.rs and topology/brep/p8.rs.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class CreatePlanarFacesWithEdgesTests
{
    /// <summary>Tracks every constructed planar boundary to its original curve slot after loop ordering.</summary>
    [Test]
    public async Task Should_trace_the_actual_edges_of_interleaved_and_reversed_boundary_curves()
    {
        SegmentRecord[][] loops =
        [
            Rectangle(3, 3, 4, 4), Rectangle(15, 0, 18, 2),
            Rectangle(0, 0, 10, 10), Rectangle(2, 2, 8, 8),
        ];
        var curves = new CurveRecord[16];
        for (var edge = 0; edge < 4; edge++)
            for (var loop = 0; loop < loops.Length; loop++)
            {
                var segment = loops[loop][edge];
                curves[edge * loops.Length + loop] = (edge + loop) % 2 == 0 ? segment : new SegmentRecord(segment.End, segment.Start);
            }

        var (record, sources) = BrepOperations.CreatePlanarFacesWithEdges(curves);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(record, validateTopology: true);
        var control = BrepOperations.CreatePlanarFaces(curves);
        var native = (await LoftCircleMatchingTests.ReadNative())["standalone-planar-islands"];
        await Assert.That(result.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(record.Faces.Length).IsEqualTo((int)native[0]);
        await Assert.That(record.Edges.Length).IsEqualTo((int)native[1]);
        await Assert.That(record.Vertices.Length).IsEqualTo((int)native[2]);
        await Assert.That(record.Faces.Length).IsEqualTo(control.Faces.Length);
        await Assert.That(record.Edges.Length).IsEqualTo(control.Edges.Length);
        await Assert.That(result.GetSurfaceArea()).IsEqualTo(71d).Within(1e-9);

        var slots = Enumerable.Range(0, curves.Length).ToArray();
        await Assert.That(sources.Select(source => source.Edge.Index).SequenceEqual(slots)).IsTrue();
        await Assert.That(sources.Select(source => source.CurveIndex).Order().SequenceEqual(slots)).IsTrue();
        await Assert.That(sources.Select(source => source.CurveIndex).SequenceEqual(slots)).IsFalse();
        foreach (var (id, curveIndex) in sources)
        {
            var expected = (SegmentRecord)curves[curveIndex];
            var edge = result.GetEdge(id);
            var first = edge.Curve.Evaluate(edge.Interval.Min);
            var second = edge.Curve.Evaluate(edge.Interval.Max);
            var start = new Point3d(expected.Start.X, expected.Start.Y, expected.Start.Z);
            var end = new Point3d(expected.End.X, expected.End.Y, expected.End.Z);
            await Assert.That(first == start && second == end || first == end && second == start).IsTrue();
            await Assert.That(result.GetRadialEdgeUses(id).Length).IsEqualTo(1);
        }
    }

    private static SegmentRecord[] Rectangle(double x, double y, double maxX, double maxY)
    {
        Coordinate3[] corners = [new(x, y, 0), new(maxX, y, 0), new(maxX, maxY, 0), new(x, maxY, 0)];
        return corners.Select((point, i) => new SegmentRecord(point, corners[(i + 1) % corners.Length])).ToArray();
    }
}
