// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the first round in chamfer_chain_ending_at_single_branch_tangent_cusp_builds_both_hands.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class NativeBeveledPrismRoundTests
{
    private const double Tolerance = 1e-8;

    [Test]
    [Arguments(0d)]
    [Arguments(20d)]
    public async Task Should_round_the_original_upright_into_the_oblique_bevel_with_held_edge_clocks(double yFace)
    {
        var (stock, source) = ReadOriginalBevel();
        var guide = Pick(source, new(20, yFace, 7));
        var snapshot = JsonSerializer.Serialize(stock);
        await Assert.That(source.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(source.GetVolume(1e-9)).IsEqualTo(7640d).Within(2e-8);
        const double radius = 1.5;
        await Assert.That(BrepOperations.TryRoundSelectedEdges(stock, [new(guide, radius)], out var output, out var faces)).IsTrue();
        var exchanged = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(output)) ??
            throw new InvalidOperationException("The original bevel and the round must survive portable exchange.");
        exchanged.ValidateTopology(requireMatchingTrimParameters: true);
        var candidate = BrepConverter.ToKernel(exchanged, validateTopology: true);
        await Assert.That(candidate.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(candidate.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That((candidate.Faces.Length, candidate.Edges.Length, candidate.Vertices.Length, candidate.Loops.Length))
            .IsEqualTo((8, 18, 12, 8));
        var round = faces.Single();
        await Assert.That(round.Index).IsEqualTo(source.Faces.Length);
        await Assert.That(candidate.GetFace(round).SurfaceLabel is CylinderFaceLabel { Radius: radius }).IsTrue();
        var debit = 14 * radius * radius * (1 - Math.PI / 4) + Math.Pow(radius, 3) * (5d / 6 - Math.PI / 4);
        await Assert.That(candidate.GetVolume(1e-9)).IsEqualTo(7640 - debit).Within(2e-8);
        for (var i = 0; i < source.Faces.Length; i++)
            await Assert.That(JsonSerializer.Serialize(exchanged.Faces[i])).IsEqualTo(JsonSerializer.Serialize(stock.Faces[i]));

        var picked = source.GetEdge(guide);
        var shortened = 0;
        for (var i = 0; i < source.Edges.Length; i++)
        {
            var id = new BrepEdgeId(i);
            if (id == guide)
                continue;
            var original = source.GetEdge(id);
            var moveStart = original.StartVertex == picked.StartVertex || original.StartVertex == picked.EndVertex;
            var moveEnd = original.EndVertex == picked.StartVertex || original.EndVertex == picked.EndVertex;
            if (!moveStart && !moveEnd)
                continue;

            shortened++;
            var kept = candidate.GetEdge(id);
            await Assert.That(moveStart
                ? original.Interval.Min < kept.Interval.Min && original.Interval.Max == kept.Interval.Max
                : original.Interval.Min == kept.Interval.Min && kept.Interval.Max < original.Interval.Max).IsTrue();
            await Assert.That(exchanged.Edges[i].IsRayTraversalReversed).IsEqualTo(stock.Edges[i].IsRayTraversalReversed);
            await Assert.That(candidate.TryBoundEdgeTrimGap(id, Tolerance, out var gap) && gap <= Tolerance).IsTrue();
            var owners = candidate.GetRadialEdgeUses(id).ToArray();
            foreach (var begun in source.GetRadialEdgeUses(id).ToArray())
            {
                var held = owners.Single(use => use.Face == begun.Face && use.LoopIndex == begun.LoopIndex && use.IsUpper == begun.IsUpper);
                var originalTrim = ReadTrim(source, begun);
                var keptTrim = ReadTrim(candidate, held);
                await Assert.That((keptTrim.DomainStart, keptTrim.DomainEnd)).IsEqualTo((kept.Interval.Min, kept.Interval.Max));
                foreach (var fraction in new[] { 0d, .5, 1d })
                {
                    var station = kept.Interval.Evaluate(fraction);
                    await Assert.That(kept.Curve.Evaluate(station).OffsetFrom(original.Curve.Evaluate(station)).Length).IsLessThan(1e-12);
                    await Assert.That(keptTrim.Evaluate(station).OffsetFrom(originalTrim.Evaluate(station)).Length).IsLessThan(1e-12);
                }
            }
        }
        await Assert.That(shortened).IsEqualTo(4);
        await Assert.That(JsonSerializer.Serialize(stock)).IsEqualTo(snapshot);

        await Assert.That(BrepOperations.TryRoundSelectedEdges(stock, [new(guide, 8)], out var refused, out var absent)).IsFalse();
        await Assert.That(refused).IsNull();
        await Assert.That(absent.IsEmpty).IsTrue();
        await Assert.That(JsonSerializer.Serialize(stock)).IsEqualTo(snapshot);
    }

    private static (BrepRecord Record, Brep Source) ReadOriginalBevel()
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 20, 20, 20);
        var source = BrepConverter.ToRecordWithRadialUses(box);
        if (!BrepOperations.TryChamferOpenEdge(source, Pick(box, new(20, 10, 20)), 6, out var beveled, out _, out _))
            throw new InvalidOperationException("Expected the native D6 top-right chamfer.");
        beveled.ValidateTopology(requireMatchingTrimParameters: true);
        return (beveled, BrepConverter.ToKernel(beveled, validateTopology: true));
    }

    private static BrepEdgeId Pick(Brep body, Point3d point) => body.ClosestEdgeTo(point)?.Edge ??
        throw new InvalidOperationException("Expected an original edge at the native pick.");

    private static ICurve3d ReadTrim(Brep body, BrepEdgeUseReference use) =>
        body.GetLoop(body.GetFace(use.Face).Loops[use.LoopIndex]).GetTrim(use.TrimIndex).ParameterCurve;
}
