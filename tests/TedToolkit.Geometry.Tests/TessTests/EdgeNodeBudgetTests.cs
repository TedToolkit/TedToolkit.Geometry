// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the edge node budget checks in solidcore-tess/src/mesher/edges.rs and mesher/mesh_tests.rs.

using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class EdgeNodeBudgetTests
{
    /// <summary>Leaves scheduled shaping samples untouched when a batch would exceed the budget.</summary>
    [Test]
    public async Task Should_keep_an_existing_edge_when_its_optional_split_batch_does_not_fit()
    {
        var line = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 10).Edges.ToArray()
            .First(edge => edge.Curve is LineSegment3d);
        var previous = Station(.25);
        var first = Station(.5);
        var second = Station(.75);
        SortedDictionary<double, AdaptiveEdgeSampling.EdgeSample>? extra = new() { [previous.Fraction] = previous };
        var original = extra;
        var before = original.ToArray();
        var oneSpace = AdaptiveEdgeSampling.MaxSamples - 1;

        var overflow = BrepTessellator.TryCommitBoundarySplitBatch(oneSpace, [previous, first, second], ref extra);

        await Assert.That(overflow.Fits).IsFalse();
        await Assert.That(overflow.Added).IsFalse();
        await Assert.That(ReferenceEquals(extra, original)).IsTrue();
        await Assert.That(original.SequenceEqual(before)).IsTrue();

        var fits = BrepTessellator.TryCommitBoundarySplitBatch(oneSpace, [previous, first, first], ref extra);
        var replay = BrepTessellator.TryCommitBoundarySplitBatch(AdaptiveEdgeSampling.MaxSamples, [previous, first], ref extra);
        var full = BrepTessellator.TryCommitBoundarySplitBatch(AdaptiveEdgeSampling.MaxSamples, [second], ref extra);

        await Assert.That(fits.Fits && fits.Added).IsTrue();
        await Assert.That(replay.Fits && !replay.Added).IsTrue();
        await Assert.That(full.Fits || full.Added).IsFalse();
        await Assert.That(ReferenceEquals(extra, original)).IsTrue();
        await Assert.That(original.Values.SequenceEqual(new[] { previous, first })).IsTrue();

        AdaptiveEdgeSampling.EdgeSample Station(double fraction)
        {
            var parameter = line.Interval.Evaluate(fraction);
            return new(fraction, parameter, line.Curve.Evaluate(parameter));
        }
    }

    /// <summary>Refuses required splits on both incident faces and preserves the entire original shared edge.</summary>
    [Test]
    public async Task Should_refuse_both_crossing_faces_and_keep_every_existing_shared_sample()
    {
        var record = CrossingSheets();
        var options = new BrepTessellationOptions(.01, maximumEdgeLength: 1);

        await Assert.That(() => BrepTessellator.TessellateAll(record, options)).Throws<NotSupportedException>()
            .WithMessageMatching("*Edge 0*20000*required boundary split*");

        var available = BrepTessellator.TessellateAvailable(record, options);

        await Assert.That(available.UnmeshedFaces.Select(face => face.Face).SequenceEqual(new[] { 0, 1 })).IsTrue();
        await Assert.That(available.UnmeshedFaces.All(face => face.Edge == 0 && face.Reason.Contains("20000", StringComparison.Ordinal))).IsTrue();
        await Assert.That(available.EdgeFaces[0].Order().SequenceEqual(new[] { 0, 1 })).IsTrue();
        await Assert.That(available.UnsampledEdges).IsEmpty();
        await Assert.That(available.Triangles.Length).IsEqualTo(2);
        await Assert.That(available.Triangles.All(triangle => triangle.Face == 2)).IsTrue();

        var edge = available.EdgeVertices[0];
        var sampleCount = AdaptiveEdgeSampling.MaxSamples - 1;
        await Assert.That(edge.SequenceEqual(Enumerable.Range(0, sampleCount))).IsTrue();
        await Assert.That(available.TopologicalVertices[0]).IsEqualTo(0);
        await Assert.That(available.TopologicalVertices[1]).IsEqualTo(sampleCount - 1);
        await Assert.That(edge.Select(index => available.Vertices[index]).Select((point, station) =>
            Math.Abs(point.X - station) < 1e-10 && point.Y == 0 && point.Z == 0).All(matches => matches)).IsTrue();
    }

    private static BrepRecord CrossingSheets()
    {
        const int length = AdaptiveEdgeSampling.MaxSamples - 2;
        Coordinate2[] uv =
        [
            new(0, 0), new(length, 0), new(length, 1), new(0, 1), new(0, -1), new(length, -1),
            new(100.25, -.25), new(100.5, .25), new(100.75, -.25),
            new(100.25, .25), new(100.75, .25), new(100.5, -.25),
            new(-4, 3), new(-3, 3), new(-3, 4), new(-4, 4),
        ];
        var points = uv.Select(point => new Coordinate3(point.X, point.Y, 0)).ToArray();
        List<EdgeRecord> edges = [];
        var shared = AddLine(0, 1);
        // Each triangular inner loop intentionally straddles the shared line at 100.375 and 100.625.
        // The strict record validates incidence; the mesher must resolve the geometric crossing.
        LoopRecord[] loops =
        [
            new([shared, AddLine(1, 2), AddLine(2, 3), AddLine(3, 0)]),
            new([AddLine(6, 7), AddLine(7, 8), AddLine(8, 6)]),
            new([shared with { IsReversed = true }, AddLine(0, 4), AddLine(4, 5), AddLine(5, 1)]),
            new([AddLine(9, 10), AddLine(10, 11), AddLine(11, 9)]),
            new([AddLine(12, 13), AddLine(13, 14), AddLine(14, 15), AddLine(15, 12)]),
        ];
        PlaneSurfaceRecord plane = new(default, new(1, 0, 0), new(0, 1, 0));
        var record = new BrepRecord(BrepRecord.CurrentVersion, [.. points.Select(point => new VertexRecord(point, null))],
            [.. edges], [.. loops],
            [
                FaceRecord.FromPlane(plane, new(0, -1, length, 1), [0, 1]),
                FaceRecord.FromPlane(plane, new(0, -1, length, 1), [2, 3]),
                FaceRecord.FromPlane(plane, new(-4, 3, -3, 4), [4]),
            ],
            [new([new(0, false), new(1, false)], []), new([new(2, false)], [])],
            [new(true, false, [new(0, false), new(1, false)])]);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        return record;

        TrimRecord AddLine(int start, int end)
        {
            var id = edges.Count;
            edges.Add(new(new SegmentRecord(points[start], points[end]), 0, 1, start, end, false, null));
            return new(id, null, false, new SplineCurve2dRecord(1, [uv[start], uv[end]], [0, 0, 1, 1]));
        }
    }
}
