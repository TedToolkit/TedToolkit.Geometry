// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the first conical chamfer in SolidCore #19967.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class NativeConicalRimChamferTests
{
    private const double Radius = 81.25;

    [Test]
    public async Task Should_create_the_compact_cone_from_the_original_cylinder_rim()
    {
        var (source, body, guide) = OriginalStock();
        var before = JsonSerializer.Serialize(source);
        await Assert.That(body.GetVolume(1e-9)).IsEqualTo(2441.753449805993).Within(1e-6);
        await Assert.That(ExactRoundBuilder.TryInsertOpenChamfer(body, guide, 2, out var result, out var face, 1e-8)).IsTrue();
        await Assert.That(BrepOperations.TryChamferOpenEdge(source, guide, 2, out var portable, out var published, out var refusal))
            .IsTrue();
        await Assert.That(refusal).IsNull();
        await Assert.That(face.Index).IsEqualTo(6);
        await Assert.That(published).IsEqualTo(face);
        if (result is null || portable is null)
            throw new InvalidOperationException("Both ordinary chamfer entries must publish the first conical inset.");
        var kernel = BrepConverter.ToRecordWithRadialUses(result);
        foreach (var snapshot in new[] { kernel, portable })
        {
            BrepConverter.ValidateRecord(snapshot);
            snapshot.ValidateTopology(requireMatchingTrimParameters: true);
            var candidate = BrepConverter.ToKernel(snapshot, validateTopology: true);
            await Assert.That((candidate.Faces.Length, candidate.Edges.Length, candidate.Vertices.Length, candidate.Loops.Length))
                .IsEqualTo((7, 15, 10, 7));
            await Assert.That(candidate.GetMaterialCensus()).IsEqualTo((1, 0));
            await Assert.That(candidate.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
            await Assert.That(candidate.CheckOutwardSolid().IsOutward).IsTrue();
            await Assert.That(candidate.GetVolume(1e-9)).IsEqualTo(2393.327639077651).Within(1e-6);
            await Assert.That(candidate.GetFace(face).SurfaceLabel is ConeFaceLabel { RadiusAtOrigin: 79.25 }).IsTrue();
            var wallPoint = new Point3d(Radius - Math.Sqrt((Radius - 1) * (Radius - 1) - 400), 24, 1);
            var cut = candidate.ClosestEdgeTo(wallPoint);
            if (cut is not { Edge: { } picked } selected)
                throw new InvalidOperationException("The native second wall guide must be present in the first compact result.");
            await Assert.That(selected.Distance).IsLessThan(1e-8);
            await Assert.That(candidate.GetEdge(picked).Curve is BSplineCurve { Degree: 2 }).IsTrue();

            foreach (var id in new[] { 0, 2, 8, 11 })
            {
                var old = source.Edges[id];
                var kept = snapshot.Edges[id];
                await Assert.That(JsonSerializer.Serialize(kept.Curve)).IsEqualTo(JsonSerializer.Serialize(old.Curve));
                await Assert.That(new ParameterInterval(kept.Start, kept.End).IsContainedBy(new(old.Start, old.End))).IsTrue();
                await Assert.That(kept.End - kept.Start).IsLessThan(old.End - old.Start);
                if (old.Uses is not { } original || kept.Uses is not { } after)
                    throw new InvalidOperationException("The two original UV occurrences must remain available.");
                foreach (var use in original)
                {
                    var match = after.Single(value => value.Face == use.Face && value.LoopIndex == use.LoopIndex &&
                        value.IsUpper == use.IsUpper);
                    var priorTrim = source.Loops[source.Faces[use.Face].Loops[use.LoopIndex]].Trims[use.TrimIndex];
                    var nextTrim = snapshot.Loops[snapshot.Faces[match.Face].Loops[match.LoopIndex]].Trims[match.TrimIndex];
                    await Assert.That(JsonSerializer.Serialize(nextTrim.ParameterCurve))
                        .IsEqualTo(JsonSerializer.Serialize(priorTrim.ParameterCurve));
                    await Assert.That(nextTrim.ParameterInterval)
                        .IsEqualTo((TrimIntervalRecord?)new TrimIntervalRecord(kept.Start, kept.End));
                }
            }
        }
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(body))).IsEqualTo(before);
    }

    [Test]
    public async Task Should_refuse_a_setback_larger_than_the_original_cylinder_ruling()
    {
        var (source, body, guide) = OriginalStock();
        var before = JsonSerializer.Serialize(source);
        await Assert.That(ExactRoundBuilder.TryInsertOpenChamfer(body, guide, 10, out var kernel, out _, 1e-8)).IsFalse();
        await Assert.That(kernel).IsNull();
        await Assert.That(BrepOperations.TryChamferOpenEdge(source, guide, 10, out var portable, out _, out _)).IsFalse();
        await Assert.That(portable).IsNull();
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(body))).IsEqualTo(before);
    }

    private static (BrepRecord Source, Brep Body, BrepEdgeId Guide) OriginalStock()
    {
        var block = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(-1, 0, 0)), 13, 24, 9);
        var cylinder = BrepPrimitives.CreateCylinder(Frame3d.Identity.Translate(new(Radius, 4, -1)), Radius, 11);
        var clipped = BrepOperations.Boolean(BrepConverter.ToRecordWithRadialUses(block), BrepConverter.ToRecordWithRadialUses(cylinder),
            BrepBooleanOperation.Intersection) ?? throw new InvalidOperationException("The original native stock must intersect.");
        var body = BrepConverter.ToKernel(clipped, validateTopology: true);
        var start = new Point3d(Radius - Math.Sqrt(Radius * Radius - 64), 12, 0);
        if (body.ClosestEdgeTo(start) is not { Edge: { } selected })
            throw new InvalidOperationException("The native circular floor trim must be selectable.");
        return (BrepConverter.ToRecordWithRadialUses(body), body, selected);
    }
}
