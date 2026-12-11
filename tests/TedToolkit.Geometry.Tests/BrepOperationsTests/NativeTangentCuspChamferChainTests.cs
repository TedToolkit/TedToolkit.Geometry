// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays chamfer_chain_ending_at_single_branch_tangent_cusp_builds_both_hands.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class NativeTangentCuspChamferChainTests
{
    private const double Tolerance = 1e-8;

    [Test]
    [Arguments(0d, false)]
    [Arguments(20d, true)]
    public async Task Should_sew_the_three_piece_chamfer_to_the_held_tangent_vertex(double yFace, bool reverse)
    {
        var (input, source) = Stock(yFace);
        var snapshot = JsonSerializer.Serialize(input);
        var seed = Pick(source, new(16.25, yFace, 17.75));
        var guides = BrepOperations.FindTangentEdgeChain(input, [seed], double.DegreesToRadians(2)).Members.ToArray();
        var cusp = yFace == 0 ? 8 : 9;
        await Assert.That(guides.Length).IsEqualTo(3);
        if (reverse)
            Array.Reverse(guides);
        await Assert.That(ExactRoundBuilder.TryInsertOpenChamfers(source, guides, .4, out var rounded, out var added, Tolerance))
            .IsTrue();
        var candidate = rounded ?? throw new InvalidOperationException("The three ruled patches must close the original solid.");
        var (output, body) = Exchange(candidate);
        await Assert.That(BrepOperations.TryBlendRunOut(input, guides, BrepBlendRunOutKind.Chamfer, [.4, .4, .4],
            out var portable, out var portableFaces)).IsTrue();
        await Assert.That(portableFaces.SequenceEqual(added)).IsTrue();
        await Assert.That(JsonSerializer.Serialize(portable)).IsEqualTo(JsonSerializer.Serialize(output));
        await Assert.That(added.SequenceEqual(new[] { new BrepFaceId(9), new BrepFaceId(10), new BrepFaceId(11) })).IsTrue();
        await Assert.That((output.Faces.Length, output.Edges.Length, output.Vertices.Length, output.Loops.Length)).IsEqualTo((12, 27, 17, 12));
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(body.GetVolume(1e-8)).IsLessThan(source.GetVolume(1e-8));
        var tip = output.Loops[output.Faces[added[^1].Index].Loops.Single()].Trims.Single(trim => trim.SingularVertex.HasValue);
        await Assert.That(tip.SingularVertex.GetValueOrDefault()).IsEqualTo(cusp);
        await Assert.That(JsonSerializer.Serialize(output.Vertices[cusp])).IsEqualTo(JsonSerializer.Serialize(input.Vertices[cusp]));

        // Points on either side of the actual first chamfer plane identify the removed
        // sliver inside the literal stock and a neighboring retained region.
        var y = yFace == 0 ? .1 : 19.9;
        await Assert.That(IsMaterial(source, new(16, y, 17.9))).IsTrue();
        await Assert.That(IsMaterial(body, new(16, y, 17.9))).IsFalse();
        await Assert.That(IsMaterial(body, new(16, y, 17))).IsTrue();

        for (var i = 0; i < input.Faces.Length; i++)
            await Assert.That(JsonSerializer.Serialize(output.Faces[i])).IsEqualTo(JsonSerializer.Serialize(input.Faces[i]));
        var clipped = new List<int>();
        for (var i = 0; i < input.Edges.Length; i++)
        {
            if (guides.Contains(new(i)))
                continue;
            var before = input.Edges[i];
            var after = output.Edges[i];
            await Assert.That(JsonSerializer.Serialize(after.Curve)).IsEqualTo(JsonSerializer.Serialize(before.Curve));
            await Assert.That(after.IsRayTraversalReversed).IsEqualTo(before.IsRayTraversalReversed);
            if (before.Start != after.Start || before.End != after.End)
            {
                clipped.Add(i);
                await Assert.That(body.GetEdge(new(i)).Interval.IsContainedBy(source.GetEdge(new(i)).Interval)).IsTrue();
            }
            var originalUses = before.Uses ?? throw new InvalidOperationException("A held edge must retain both authored uses.");
            var survivingUses = after.Uses ?? throw new InvalidOperationException("A held edge must preserve its authored ordering.");
            await Assert.That(survivingUses.Select(use => (use.Face, use.LoopIndex, use.IsUpper))
                .SequenceEqual(originalUses.Select(use => (use.Face, use.LoopIndex, use.IsUpper)))).IsTrue();
            for (var j = 0; j < originalUses.Length; j++)
                await Assert.That(JsonSerializer.Serialize(Use(output, survivingUses[j]).ParameterCurve))
                    .IsEqualTo(JsonSerializer.Serialize(Use(input, originalUses[j]).ParameterCurve));
        }
        await Assert.That(clipped.SequenceEqual(yFace == 0 ? new[] { 4, 5, 15, 18 } : [5, 6, 15, 18])).IsTrue();
        await Assert.That(BrepOperations.TryBlendRunOut(input, guides, BrepBlendRunOutKind.Chamfer, [.4, .41, .4],
            out var unequal, out var unequalFaces)).IsFalse();
        await Assert.That(unequal).IsNull();
        await Assert.That(unequalFaces.IsEmpty).IsTrue();
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(source))).IsEqualTo(snapshot);

        static bool IsMaterial(Brep brep, Point3d point) =>
            brep.ClassifyPoint(point, includeBoundary: false).Region is { } region && !brep.GetRegion(region).IsVoid;
    }

    private static TrimRecord Use(BrepRecord record, EdgeUseReferenceRecord use) =>
        record.Loops[record.Faces[use.Face].Loops[use.LoopIndex]].Trims[use.TrimIndex];

    private static (BrepRecord Record, Brep Body) Stock(double y)
    {
        var stock = BrepPrimitives.CreateBox(Frame3d.Identity, 20, 20, 20);
        if (!BrepOperations.TryChamferOpenEdge(BrepConverter.ToRecordWithRadialUses(stock), Pick(stock, new(20, 10, 20)),
                6, out var bevel, out _, out _))
            throw new InvalidOperationException("The native D6 bevel must build.");
        stock = BrepConverter.ToKernel(bevel, validateTopology: true);
        if (!ExactRoundBuilder.TryInsertOpenRound(stock, Pick(stock, new(20, y, 7)), 1.5, out var upright, out _, Tolerance))
            throw new InvalidOperationException("The native upright round must build.");
        (_, stock) = Exchange(upright);
        if (!ExactRoundBuilder.TryInsertOpenRound(stock, Pick(stock, new(20, 10, 14)), 1, out var transverse, out _, Tolerance))
            throw new InvalidOperationException("The native transverse round must build.");
        return Exchange(transverse);
    }

    private static (BrepRecord Record, Brep Body) Exchange(Brep body)
    {
        var record = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(body))) ??
            throw new InvalidOperationException("The body must survive portable exchange.");
        BrepConverter.ValidateRecord(record);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        return (record, BrepConverter.ToKernel(record, validateTopology: true));
    }

    private static BrepEdgeId Pick(Brep body, Point3d point) => body.ClosestEdgeTo(point)?.Edge ??
        throw new InvalidOperationException("The native stock edge must be selectable.");
}
