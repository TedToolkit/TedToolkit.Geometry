// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the equal and unequal box corner cases in solidcore-ops/tests/blend_chamfer_corner.rs.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepTests;

internal sealed class TrihedralChamferFacetTests
{
    private const double Tolerance = 1e-8;

    /// <summary>Checks the complete triangular corner's volume, cap crossings and same-parameter shared trims.</summary>
    [Test]
    [Arguments(false, false)]
    [Arguments(false, true)]
    [Arguments(true, false)]
    [Arguments(true, true)]
    public async Task Should_close_three_convex_chamfers_with_the_native_facet(bool unequal, bool movedAndReordered)
    {
        var frame = movedAndReordered
            ? Frame3d.Identity.Rotate(new(1, 2, 3), .57).Translate(new(17, -11, 5))
            : Frame3d.Identity;
        double[] setbacks = unequal ? [2, 3, 4] : [2, 2, 2];
        var (source, vertex, picks) = BoxCorner(frame, setbacks);
        if (movedAndReordered)
            Array.Reverse(picks);

        var result = BrepOperations.ChamferCorner(source, vertex, picks, Tolerance);
        await Assert.That(result.HasValue).IsTrue();
        var (output, faces) = result!.Value;
        var exchanged = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(output))!;
        exchanged.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(exchanged, validateTopology: true);
        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((10, 21, 13));
        await Assert.That(exchanged.Faces[0].MassAttribute).IsEqualTo(source.Faces[0].MassAttribute);

        // Both closed forms are in the native tests. The equal facet adds 2/3 to the mitre cut of 174.
        var expectedVolume = unequal ? 24000 - 356d : 24000 - 174d - 2d / 3;
        await Assert.That(body.GetVolume(1e-10)).IsEqualTo(expectedVolume).Within(Tolerance);
        var facet = faces.Single();
        var cap = body.GetFace(facet);
        await Assert.That(cap.Plane).IsNotNull();
        var expectedArea = unequal ? .5 * Math.Sqrt(197) : 2 * Math.Sqrt(3);
        await Assert.That(body.GetFaceArea(facet, 1e-10)).IsEqualTo(expectedArea).Within(Tolerance);
        var capEdges = body.GetLoop(cap.Loops.ToArray().Single()).Edges.ToArray();
        await Assert.That(capEdges.Length).IsEqualTo(3);

        // In the native corner frame, u=40-x, v=30-y, w=20-z.
        Point3d[] expectedCrossings = unequal
            ? [new(3, 2, 0), new(4, 0, 2), new(0, 4, 3)]
            : [new(2, 2, 0), new(2, 0, 2), new(0, 2, 2)];
        var corners = new HashSet<BrepVertexId>();
        var neighbors = new HashSet<BrepFaceId>();
        foreach (var use in capEdges)
        {
            var edge = body.GetEdge(use.Edge);
            corners.Add(edge.StartVertex!.Value);
            corners.Add(edge.EndVertex!.Value);
            var radial = body.GetRadialEdgeUses(use.Edge).ToArray();
            await Assert.That(radial.Length).IsEqualTo(2);
            await Assert.That(radial.Count(item => item.Face == facet)).IsEqualTo(1);
            neighbors.Add(radial.Single(item => item.Face != facet).Face);
            var authoredUses = exchanged.Edges[use.Edge.Index].Uses!.Value;
            await Assert.That(authoredUses.SequenceEqual(radial.Select(item =>
                new EdgeUseReferenceRecord(item.Face.Index, item.LoopIndex, item.TrimIndex, item.IsUpper)))).IsTrue();

            foreach (var occurrence in radial)
            {
                var face = exchanged.Faces[occurrence.Face.Index];
                var trim = exchanged.Loops[face.Loops[occurrence.LoopIndex]].Trims[occurrence.TrimIndex];
                await Assert.That(trim.Edge).IsEqualTo(use.Edge.Index);
                foreach (var fraction in new[] { .23, .68 })
                {
                    var directed = trim.IsReversed ? 1 - fraction : fraction;
                    await Assert.That(body.TryEvaluateEdgeUseUv(occurrence, new(occurrence.Face, false), directed,
                        out var uv, recoverMissingTrim: false)).IsTrue();
                    await Assert.That(uv.IsProjected).IsFalse();
                    var lift = body.GetFace(occurrence.Face).Surface.Evaluate(uv.Point.X, uv.Point.Y);
                    var point = edge.Curve.Evaluate(edge.Interval.Evaluate(fraction));
                    await Assert.That(lift.OffsetFrom(point).Length).IsLessThan(Tolerance);
                }
            }
        }

        await Assert.That(neighbors.Select(face => face.Index).Order().SequenceEqual([6, 7, 8])).IsTrue();
        await Assert.That(corners.Count).IsEqualTo(3);
        foreach (var expected in expectedCrossings)
        {
            var world = frame.ToWorld(new Point3d(40 - expected.X, 30 - expected.Y, 20 - expected.Z));
            await Assert.That(corners.Count(id => body.GetVertex(id).Point.OffsetFrom(world).Length <= Tolerance)).IsEqualTo(1);
        }
    }

    /// <summary>Refuses a consumed crossing or a mitre inside the native clearance margin without changing the source.</summary>
    [Test]
    [Arguments(0d, 3d, 1e-8)]
    [Arguments(1e6, 3d - 1.6e-7, 1e-5)]
    public async Task Should_refuse_when_the_mitre_lacks_clearance_without_mutation(double shift, double widest, double tolerance)
    {
        // For the translated box the widest chamfer leaves an 8e-8 inward clearance at the mitre,
        // inside the part-scale gate (about 1e-7), though the neighboring rail crossings clear it.
        var frame = Frame3d.Identity.Translate(new(shift, 0, 0));
        var (source, vertex, picks) = BoxCorner(frame, [1, 2, widest]);
        var before = JsonSerializer.Serialize(source);
        Array.Reverse(picks);

        await Assert.That(BrepOperations.ChamferCorner(source, vertex, picks, tolerance).HasValue).IsFalse();
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(before);
        var body = BrepConverter.ToKernel(source, validateTopology: true);
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((6, 12, 8));
        await Assert.That(body.GetVolume(1e-10)).IsEqualTo(24000d).Within(tolerance);
    }

    /// <summary>Names the too-wide input edge and verifies that its reported setback alone closes the pinned box corner.</summary>
    [Test]
    [Arguments(1e-5, false, true)]
    [Arguments(3e-5, true, true)]
    [Arguments(.002, true, false)]
    public async Task Should_report_only_a_buildable_retry_for_a_too_wide_trihedral_chamfer(
        double rawEdgeTolerance, bool reverse, bool hasFit)
    {
        var (stock, vertex, picks) = BoxCorner(Frame3d.Identity, [1, 2, 3]);
        var limiting = picks[2].Edge;
        var source = stock with
        {
            Tolerance = 2e-5,
            Edges = stock.Edges.SetItem(limiting.Index, stock.Edges[limiting.Index] with { Tolerance = rawEdgeTolerance }),
        };
        if (reverse)
            Array.Reverse(picks);
        var before = JsonSerializer.Serialize(source);
        var originalPicks = picks.ToArray();

        var result = BrepOperations.ChamferCorner(source, vertex, picks, out var refusal, Tolerance);
        await Assert.That(result.HasValue).IsFalse();
        await Assert.That(refusal.HasValue).IsEqualTo(hasFit);
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(before);
        await Assert.That(picks.SequenceEqual(originalPicks)).IsTrue();
        if (!hasFit)
            return;

        var fit = refusal!.Value;
        await Assert.That(fit.Edge).IsEqualTo(limiting);
        await Assert.That(fit.EdgeMidpoint).IsEqualTo(new Coordinate3(40, 30, 10));
        await Assert.That(fit.RetrySetback).IsEqualTo(3 - 1000 * rawEdgeTolerance).Within(1e-12);
        var retryPicks = picks.Select(pick =>
            (pick.Edge, Setback: pick.Edge == limiting ? fit.RetrySetback : pick.Setback)).ToArray();
        var retry = BrepOperations.ChamferCorner(source, vertex, retryPicks, out var retryRefusal, Tolerance);
        await Assert.That(retry.HasValue).IsTrue();
        await Assert.That(retryRefusal.HasValue).IsFalse();

        var (output, faces) = retry!.Value;
        var exchanged = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(output))!;
        exchanged.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(exchanged, validateTopology: true);
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((10, 21, 13));
        var corner = faces.Single();
        var first = new Point3d(2, 1, 0);
        var second = new Point3d(fit.RetrySetback, 0, 1);
        var third = new Point3d(0, fit.RetrySetback, 2);
        var area = second.OffsetFrom(first).Cross(third.OffsetFrom(first)).Length / 2;
        await Assert.That(body.GetFaceArea(corner, 1e-10)).IsEqualTo(area).Within(Tolerance);
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(before);
    }

    private static (BrepRecord Source, BrepVertexId Vertex, (BrepEdgeId Edge, double Setback)[] Picks) BoxCorner(
        Frame3d frame, double[] setbacks)
    {
        var body = BrepPrimitives.CreateBox(frame, 40, 30, 20).WithFaceMassAttribute(new(0), new(7, .125));
        var vertices = body.Vertices.ToArray();
        var edges = body.Edges.ToArray();
        var tip = VertexAt(new(40, 30, 20));
        Point3d[] endpointPositions = [new(0, 30, 20), new(40, 0, 20), new(40, 30, 0)];
        var picks = endpointPositions.Select((point, i) =>
        {
            var far = VertexAt(point);
            var id = new BrepEdgeId(Array.FindIndex(edges, edge =>
                edge.StartVertex == tip && edge.EndVertex == far || edge.StartVertex == far && edge.EndVertex == tip));
            return (id, setbacks[i]);
        }).ToArray();
        return (BrepConverter.ToRecordWithRadialUses(body), tip, picks);

        BrepVertexId VertexAt(Point3d position) => new(Array.FindIndex(vertices,
            vertex => vertex.Point.OffsetFrom(frame.ToWorld(position)).Length <= Tolerance));
    }
}
