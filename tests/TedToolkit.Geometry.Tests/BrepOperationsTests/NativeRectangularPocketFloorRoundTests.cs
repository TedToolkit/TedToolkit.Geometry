// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Uses the original planar guides from SolidCore #23835 before the opposed boss rail is built.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class NativeRectangularPocketFloorRoundTests
{
    private const double Tolerance = 1e-8;

    [Test]
    [Arguments(1d, false)]
    [Arguments(1d, true)]
    [Arguments(.5d, true)]
    public async Task Should_close_the_four_mitred_wall_rounds_with_the_original_floor_and_held_boss(double size, bool withBoss)
    {
        var (record, source, floor, rounds) = CreatePocket(size, withBoss ? 15 - 2 * size : null);
        var original = JsonSerializer.Serialize(record);
        await Assert.That(source.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        var otherOrder = new[] { rounds[2], rounds[0], rounds[3], rounds[1] };
        if (!source.TryRoundRectangularPocketFloor(rounds, Tolerance, default, out var result, out var made) ||
            !source.TryRoundRectangularPocketFloor(otherOrder, Tolerance, default, out var permuted, out var sameFaces))
            throw new InvalidOperationException("The four original pocket guides must close in both selection orders.");
        await Assert.That(made).IsEquivalentTo(Enumerable.Range(source.Faces.Length, 4).Select(i => new BrepFaceId(i)).ToArray());
        await Assert.That(sameFaces.SequenceEqual(made)).IsTrue();
        var saved = BrepConverter.ToRecordWithRadialUses(result);
        var serialized = JsonSerializer.Serialize(saved);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(permuted))).IsEqualTo(serialized);
        if (!BrepOperations.TryRoundSelectedEdgesWithRefusal(record, rounds, out var portable, out var portableFaces, out var refusal) ||
            !BrepOperations.TryRoundSelectedEdges(record, otherOrder, out var otherPortable, out var otherFaces))
            throw new InvalidOperationException($"The ordinary portable operation refused the four original guides: {refusal}.");
        await Assert.That(refusal).IsNull();
        await Assert.That(portableFaces.SequenceEqual(made) && otherFaces.SequenceEqual(made)).IsTrue();
        await Assert.That(JsonSerializer.Serialize(portable)).IsEqualTo(serialized);
        await Assert.That(JsonSerializer.Serialize(otherPortable)).IsEqualTo(serialized);
        var copy = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(portable))
            ?? throw new InvalidOperationException("The result must survive strict record exchange.");
        BrepConverter.ValidateRecord(copy);
        copy.ValidateTopology(requireMatchingTrimParameters: true);
        var closed = BrepConverter.ToKernel(copy, validateTopology: true);
        await Assert.That(closed.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(closed.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(closed.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((closed.Faces.Length - source.Faces.Length, closed.Edges.Length - source.Edges.Length,
            closed.Vertices.Length - source.Vertices.Length, closed.Loops.Length - source.Loops.Length)).IsEqualTo((4, 8, 4, 4));
        await Assert.That(closed.GetVolume(Tolerance) - source.GetVolume(Tolerance)).IsEqualTo(
            160 * size * size * (1 - Math.PI / 4) - 4 * size * size * size * (5d / 3 - Math.PI / 2)).Within(2e-6);

        for (var face = 0; face < source.Faces.Length; face++)
            await Assert.That(ReferenceEquals(source.Faces[face], result.Faces[face])).IsTrue();
        foreach (var face in made)
        {
            await Assert.That(result.GetFace(face).SurfaceLabel is CylinderFaceLabel { Radius: var radius } && radius == size).IsTrue();
            foreach (var use in result.GetLoop(result.GetFace(face).Loops[0]).Edges.ToArray())
            {
                await Assert.That(closed.TryBoundEdgeTrimGap(use.Edge, Tolerance, out var lift)).IsTrue();
                await Assert.That(lift).IsLessThanOrEqualTo(Tolerance);
            }
        }
        var edited = rounds.Select(request => request.Edge).ToHashSet();
        var clipped = 0;
        for (var i = 0; i < source.Edges.Length; i++)
        {
            var id = new BrepEdgeId(i);
            var prior = source.GetEdge(id);
            var held = result.GetEdge(id);
            await Assert.That(held.RayTraversalIsReversed).IsEqualTo(prior.RayTraversalIsReversed);
            if (edited.Contains(id))
                continue;
            await Assert.That(ReferenceEquals(prior.Curve, held.Curve)).IsTrue();
            if (prior.Interval == held.Interval)
            {
                await Assert.That(JsonSerializer.Serialize(saved.Edges[i])).IsEqualTo(JsonSerializer.Serialize(record.Edges[i]));
                continue;
            }
            clipped++;
            await Assert.That(held.Interval.IsContainedBy(prior.Interval)).IsTrue();
            await Assert.That(held.Interval.Min == prior.Interval.Min || held.Interval.Max == prior.Interval.Max).IsTrue();
            await Assert.That(held.Tolerance).IsEqualTo(prior.Tolerance);
            foreach (var occurrence in source.GetRadialEdgeUses(id).ToArray())
            {
                var loop = source.GetFace(occurrence.Face).Loops[occurrence.LoopIndex];
                var before = source.GetLoop(loop).GetTrim(occurrence.TrimIndex);
                var after = result.GetLoop(loop).GetTrim(occurrence.TrimIndex);
                var basis = before.ParameterCurve is BoundedUvCurve bounded ? bounded.Source : before.ParameterCurve;
                await Assert.That(after.ParameterCurve is BoundedUvCurve kept && ReferenceEquals(kept.Source, basis) &&
                    (kept.DomainStart, kept.DomainEnd) == (held.Interval.Min, held.Interval.Max)).IsTrue();
                await Assert.That(after.IsReversed).IsEqualTo(before.IsReversed);
            }
        }
        await Assert.That(clipped).IsEqualTo(4);
        if (withBoss)
        {
            var hole = source.GetFace(floor).Loops[1];
            await Assert.That(ReferenceEquals(source.GetLoop(hole), result.GetLoop(hole))).IsTrue();
            await Assert.That(JsonSerializer.Serialize(saved.Loops[hole.Index])).IsEqualTo(JsonSerializer.Serialize(record.Loops[hole.Index]));
        }
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(source))).IsEqualTo(original);
    }

    [Test]
    public async Task Should_refuse_a_held_boss_inside_the_wall_band_and_leave_the_source_reusable()
    {
        var (record, source, _, rounds) = CreatePocket(1, 14.25);
        var before = JsonSerializer.Serialize(record);
        await Assert.That(source.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(source.TryRoundRectangularPocketFloor(rounds, Tolerance, default, out var absent, out var noFaces)).IsFalse();
        await Assert.That(absent).IsNull();
        await Assert.That(noFaces.Length).IsEqualTo(0);
        await Assert.That(BrepOperations.TryRoundSelectedEdgesWithRefusal(record, rounds, out var portable,
            out var portableFaces, out _)).IsFalse();
        await Assert.That(portable).IsNull();
        await Assert.That(portableFaces.Length).IsEqualTo(0);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(source))).IsEqualTo(before);
    }

    private static (BrepRecord Record, Brep Source, BrepFaceId Floor, BrepEdgeRound[] Rounds) CreatePocket(double radius, double? bossX)
    {
        var plate = Record(BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(-45, -45, 0)), 90, 90, 8));
        var cutter = Record(BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(-20, -20, 3)), 40, 40, 8));
        var cavity = BrepOperations.Boolean(plate, cutter, BrepBooleanOperation.Difference)
            ?? throw new InvalidOperationException("The original rectangular pocket must subtract normally.");
        if (bossX is { } x)
        {
            var boss = BrepPrimitives.CreateCylinder(Frame3d.Identity.Translate(new(x, 0, 2)), 5, 6);
            cavity = BrepOperations.Boolean(cavity, Record(boss), BrepBooleanOperation.Union)
                ?? throw new InvalidOperationException("The original internal boss must join normally.");
        }
        BrepConverter.ValidateRecord(cavity);
        cavity.ValidateTopology(requireMatchingTrimParameters: true);
        var source = BrepConverter.ToKernel(cavity, validateTopology: true);
        Point3d[] picks = [new(20, 0, 3), new(-20, 0, 3), new(0, 20, 3), new(0, -20, 3)];
        var rounds = Array.ConvertAll(picks, point => new BrepEdgeRound(source.ClosestEdgeTo(point)?.Edge ??
            throw new InvalidOperationException("The original straight guide must be found."), radius));
        var floor = source.GetRadialEdgeUses(rounds[0].Edge).ToArray().Select(use => use.Face)
            .Single(face => rounds.All(request => source.GetRadialEdgeUses(request.Edge).ToArray().Any(use => use.Face == face)));
        return (cavity, source, floor, rounds);

        static BrepRecord Record(Brep solid) => BrepConverter.ToRecordWithRadialUses(solid);
    }
}
