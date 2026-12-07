// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the authored pcurve range and edge parameter checks in solidcore-tess/src/mesher/mod.rs::boundary.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class AvailableTrimParameterRangeTests
{
    /// <summary>Checks authored trim ranges through both available mesh entry points while preserving shared edge samples.</summary>
    [Test]
    [Arguments(-3d, 0d, true, 1, null)]
    [Arguments(-3d, 4e-9, true, 3, null)]
    [Arguments(-3d, 2e-8, true, 1, "UV trim spans")]
    [Arguments(-3d, 2e-8, false, 3, "UV trim spans")]
    [Arguments(1e9, .5d, true, 3, "off the edge")]
    public async Task Should_check_each_face_trim_in_its_shared_edge_parameter_chart(double start, double shift,
        bool reversed, int planningDegree, string? refusal)
    {
        const int edgeId = 0;
        var record = BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreateBox(Frame3d.Identity, 10, 6, 4));
        var edge = record.Edges[edgeId];
        var end = start + 8;
        var a = record.Vertices[edge.StartVertex!.Value].Point;
        var b = record.Vertices[edge.EndVertex!.Value].Point;
        record = record with { Edges = record.Edges.SetItem(edgeId,
            edge with { Curve = new SplineCurveRecord(1, [a, b], [start, start, end, end], []), Start = start, End = end }) };
        var uses = Enumerable.Range(0, record.Faces.Length).SelectMany(face => record.Faces[face].Loops.SelectMany(loop =>
            record.Loops[loop].Trims.Select((trim, index) => (Face: face, Loop: loop, Index: index, Trim: trim))))
            .Where(use => use.Trim.Edge == edgeId).ToArray();
        var chosen = uses.Single(use => use.Trim.IsReversed == reversed);
        foreach (var use in uses)
            record = WithRange(record, use.Loop, use.Index, start, end);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var settings = new BrepTessellationOptions(.001, maximumEdgeLength: 2)
        {
            IncludeCornerNormals = true,
            MaximumPlanningDegreeOfParallelism = planningDegree,
        };
        var baseline = BrepTessellator.TessellateAvailable(record, settings);
        await Assert.That(baseline.UnmeshedFaces.IsEmpty).IsTrue();
        await Assert.That(baseline.EdgeVertices[edgeId].Length).IsGreaterThan(2);

        var changed = WithRange(record, chosen.Loop, chosen.Index, start + shift, end + shift,
            (SegmentRecord)chosen.Trim.ParameterCurve);
        changed.ValidateTopology();
        var observed = BrepTessellator.TessellateAvailable(changed, settings);
        var prepared = BrepTessellator.PrepareAvailable(changed, settings).Evaluate();

        await Assert.That(prepared.UnmeshedFaces.SequenceEqual(observed.UnmeshedFaces)).IsTrue();
        await Assert.That(prepared.UnsampledEdges.SequenceEqual(observed.UnsampledEdges)).IsTrue();
        await Assert.That(prepared.Vertices.SequenceEqual(observed.Vertices)).IsTrue();
        await Assert.That(prepared.Triangles.SequenceEqual(observed.Triangles)).IsTrue();
        await Assert.That(prepared.CornerNormals.SequenceEqual(observed.CornerNormals)).IsTrue();
        await Assert.That(prepared.TopologicalVertices.SequenceEqual(observed.TopologicalVertices)).IsTrue();
        await Assert.That(prepared.EdgeVertices.Length).IsEqualTo(observed.EdgeVertices.Length);
        await Assert.That(prepared.EdgeVertices.Zip(observed.EdgeVertices, (a, b) => a.SequenceEqual(b)).All(same => same)).IsTrue();
        await Assert.That(prepared.EdgeFaces.Length).IsEqualTo(observed.EdgeFaces.Length);
        await Assert.That(prepared.EdgeFaces.Zip(observed.EdgeFaces, (a, b) => a.SequenceEqual(b)).All(same => same)).IsTrue();

        await Assert.That(observed.UnsampledEdges.IsEmpty).IsTrue();
        await Assert.That(observed.EdgeFaces[edgeId].Order().SequenceEqual(uses.Select(use => use.Face).Order())).IsTrue();
        await Assert.That(observed.EdgeVertices[edgeId].Select(i => observed.Vertices[i])
            .SequenceEqual(baseline.EdgeVertices[edgeId].Select(i => baseline.Vertices[i]))).IsTrue();
        if (refusal is null)
        {
            await Assert.That(observed.UnmeshedFaces.IsEmpty).IsTrue();
            await Assert.That(observed.Triangles.Select(triangle => triangle.Face).Distinct().Count()).IsEqualTo(6);
        }
        else
        {
            var failed = observed.UnmeshedFaces.Single();
            await Assert.That(failed.Face).IsEqualTo(chosen.Face);
            await Assert.That(failed.Edge).IsEqualTo((int?)edgeId);
            await Assert.That(failed.Reason.Contains(refusal, StringComparison.Ordinal)).IsTrue();
            await Assert.That(observed.Triangles.Select(triangle => triangle.Face).Distinct().Order()
                .SequenceEqual(Enumerable.Range(0, 6).Where(face => face != chosen.Face))).IsTrue();
        }
    }

    private static BrepRecord WithRange(BrepRecord record, int loopId, int trimIndex, double start, double end,
        SegmentRecord? original = null)
    {
        var loop = record.Loops[loopId];
        var trim = loop.Trims[trimIndex];
        var segment = original ?? (SegmentRecord)trim.ParameterCurve;
        var extended = new Coordinate3(2 * segment.Start.X - segment.End.X,
            2 * segment.Start.Y - segment.End.Y, 2 * segment.Start.Z - segment.End.Z);
        var carrierStart = start - (end - start);
        var pcurve = new SplineCurveRecord(1, [extended, segment.End], [carrierStart, carrierStart, end, end], []);
        // The wider carrier remains in its chart. Only the active window is compared with the edge range.
        var updated = trim with { ParameterCurve = pcurve, ParameterInterval = new(start, end) };
        return record with { Loops = record.Loops.SetItem(loopId, loop with { Trims = loop.Trims.SetItem(trimIndex, updated) }) };
    }
}
