// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays solidcore-ops/tests/blend.rs::a_round_too_small_to_change_the_part_is_refused.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class NativeShallowPlanarPrismRoundTests
{
    private const double Zone = 1e-5;
    private const double Turn = .08727771294946145;

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_refuse_the_original_round_that_lies_within_the_shallow_crease_zone(bool analytic)
    {
        var (input, source, guide) = ReadStock(analytic);
        var snapshot = JsonSerializer.Serialize(input);
        await Assert.That(source.Tolerance).IsEqualTo(Zone);
        await Assert.That(source.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(source.GetVolume(1e-9)).IsEqualTo(978.125).Within(1e-10);
        const double requested = .0001;
        await Assert.That(ExactRoundBuilder.TryInsertOpenRound(source, guide, requested, out var kernel, out var made)).IsFalse();
        await Assert.That(kernel).IsNull();
        await Assert.That(made).IsEqualTo(default(BrepFaceId));
        var picked = new BrepEdgeRound(guide, requested);
        await Assert.That(BrepOperations.TryRoundSelectedEdgesWithRefusal(input, [picked], out var portable, out var faces, out var reason))
            .IsFalse();
        await Assert.That(portable).IsNull();
        await Assert.That(faces.IsEmpty).IsTrue();
        if (reason is not BrepSelectedRoundRefusal.RoundTooSmall resolution)
            throw new InvalidOperationException("The original five-degree bevel must name its section resolution.");
        await Assert.That(resolution.Details.Edge).IsEqualTo(guide);
        await Assert.That(resolution.Details.TurnRadians).IsEqualTo(Turn).Within(1e-12);
        await Assert.That(resolution.Details.Tolerance).IsEqualTo(Zone);
        var chord = 8 * Zone / (2 * Math.Sin(Turn / 2)) * (1 + 1e-6);
        var sagitta = Zone / (1 / Math.Cos(Turn / 2) - 1);
        await Assert.That(resolution.Details.SmallestRadius).IsEqualTo(Math.Max(chord, sagitta)).Within(1e-12);
        await Assert.That(BrepOperations.TryRoundSelectedEdges(input, [picked], out _, out _, out var legacy)).IsFalse();
        await Assert.That(legacy.HasValue && legacy.Value == resolution.Details).IsTrue();
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(source))).IsEqualTo(snapshot);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_form_the_native_half_unit_round_and_keep_the_original_four_end_clocks(bool analytic)
    {
        var (input, source, guide) = ReadStock(analytic);
        var snapshot = JsonSerializer.Serialize(input);
        const double radius = .5;
        await Assert.That(ExactRoundBuilder.TryInsertOpenRound(source, guide, radius, out var kernel, out var kernelFace)).IsTrue();
        await Assert.That(BrepOperations.TryRoundSelectedEdgesWithRefusal(input, [new(guide, radius)], out var portable,
            out var portableFaces, out var refusal)).IsTrue();
        await Assert.That(refusal).IsNull();
        await Assert.That(portableFaces.Single()).IsEqualTo(kernelFace);
        await Assert.That(kernelFace.Index).IsEqualTo(7);
        if (portable is null || kernel is null)
            throw new InvalidOperationException("Both original sections must construct the native positive round.");
        var text = JsonSerializer.Serialize(portable);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(kernel))).IsEqualTo(text);
        var record = JsonSerializer.Deserialize<BrepRecord>(text) ??
            throw new InvalidOperationException("The five-degree round must survive strict exchange.");
        var body = ReadStrict(record);
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length, body.Loops.Length)).IsEqualTo((8, 18, 12, 8));
        await Assert.That(body.GetFace(kernelFace).SurfaceLabel is CylinderFaceLabel { Radius: radius }).IsTrue();
        var removed = 5 * radius * radius * (Math.Tan(Turn / 2) - Turn / 2);
        await Assert.That(source.GetVolume(1e-9) - body.GetVolume(1e-9)).IsEqualTo(removed).Within(1e-10);
        for (var i = 0; i < input.Faces.Length; i++)
            await Assert.That(JsonSerializer.Serialize(record.Faces[i])).IsEqualTo(JsonSerializer.Serialize(input.Faces[i]));

        var clipped = new List<int>();
        for (var i = 0; i < input.Edges.Length; i++)
        {
            if (i == guide.Index)
                continue;
            var before = input.Edges[i];
            var after = record.Edges[i];
            await Assert.That(JsonSerializer.Serialize(after.Curve)).IsEqualTo(JsonSerializer.Serialize(before.Curve));
            await Assert.That((after.Tolerance, after.IsRayTraversalReversed)).IsEqualTo((before.Tolerance, before.IsRayTraversalReversed));
            var oldUses = before.Uses ?? throw new InvalidOperationException("Original edge must have authored owners.");
            var newUses = after.Uses ?? throw new InvalidOperationException("Held edge must keep its authored owners.");
            await Assert.That(newUses.Select(use => (use.Face, use.LoopIndex, use.IsUpper))
                .SequenceEqual(oldUses.Select(use => (use.Face, use.LoopIndex, use.IsUpper)))).IsTrue();
            if (before.Start == after.Start && before.End == after.End)
                continue;
            clipped.Add(i);
            await Assert.That(new ParameterInterval(after.Start, after.End).IsContainedBy(new(before.Start, before.End))).IsTrue();
            await Assert.That(body.TryBoundEdgeTrimGap(new(i), 1e-8, out _)).IsTrue();
            for (var j = 0; j < oldUses.Length; j++)
            {
                var oldTrim = ReadTrim(input, oldUses[j]);
                var newTrim = ReadTrim(record, newUses[j]);
                await Assert.That(JsonSerializer.Serialize(newTrim.ParameterCurve)).IsEqualTo(JsonSerializer.Serialize(oldTrim.ParameterCurve));
                await Assert.That(newTrim.ParameterInterval).IsEqualTo((TrimIntervalRecord?)new TrimIntervalRecord(after.Start, after.End));
                await Assert.That(newTrim.IsReversed).IsEqualTo(oldTrim.IsReversed);
            }
        }
        await Assert.That(clipped.SequenceEqual([3, 4, 8, 9])).IsTrue();
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(source))).IsEqualTo(snapshot);
    }

    private static (BrepRecord Record, Brep Body, BrepEdgeId Guide) ReadStock(bool analytic)
    {
        Point2d[] corners = [new(0, 0), new(10, 0), new(20, .875), new(20, 10), new(0, 10)];
        var profile = corners.Select((point, i) => new ProfileLine(point, corners[(i + 1) % corners.Length])).ToArray();
        var primitive = analytic
            ? BrepPrimitives.CreateProfilePrism(new PlanarProfileRegion(new PlanarProfileLoop([.. profile])), Frame3d.Identity, 0, 5)
            : BrepPrimitives.CreateExtrusion(profile.Select(line => (ICurve3d)new LineSegment3d(
                new(line.Start.X, line.Start.Y, 0), new(line.End.X, line.End.Y, 0))).ToArray(), new(0, 0, 1), 5);
        var input = BrepConverter.ToRecordWithRadialUses(primitive);
        var body = ReadStrict(input);
        var guide = body.ClosestEdgeTo(new(10, 0, 2.5))?.Edge ??
            throw new InvalidOperationException("The original shallow crease must remain selectable.");
        return (input, body, guide);
    }

    private static Brep ReadStrict(BrepRecord record)
    {
        BrepConverter.ValidateRecord(record);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        return BrepConverter.ToKernel(record, validateTopology: true);
    }

    private static TrimRecord ReadTrim(BrepRecord record, EdgeUseReferenceRecord use) =>
        record.Loops[record.Faces[use.Face].Loops[use.LoopIndex]].Trims[use.TrimIndex];
}
