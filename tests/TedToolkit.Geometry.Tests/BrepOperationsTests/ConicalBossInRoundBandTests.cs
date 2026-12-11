// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays fork_eb883ad_keep_features.rs::a_boss_leaning_past_the_angular_tolerance_is_refused_as_the_fork.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class ConicalBossInRoundBandTests
{
    [Test]
    [Arguments(2.9, 23486.59175062265)]
    [Arguments(5, 23501.985554625244)]
    public async Task A_shallow_conical_boss_keeps_its_rim_over_a_circular_round(double height, double pinnedVolume)
    {
        var block = BrepPrimitives.CreateBox(Frame3d.Identity, 40, 30, 20);
        var cone = BrepPrimitives.CreateCone(Frame3d.Identity.Translate(new(20, 4, 20)), 2, 1, height);
        var original = Brep.Boolean(block, cone, BrepBooleanOperation.Union);
        var edge = original.ClosestEdgeTo(new(20, 0, 20))!.Value.Edge!.Value;
        var ok = BrepOperations.TryRoundSelectedEdgesWithRefusal(BrepConverter.ToRecordWithRadialUses(original),
            [new(edge, 8)], out var record, out var added, out var refusal);
        await Assert.That(ok).IsTrue();
        await Assert.That(refusal).IsNull();
        await Assert.That(added.Length).IsEqualTo(1);
        record!.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(body.Faces.Length).IsEqualTo(11);
        await Assert.That(body.IsManifoldSolid && body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();
        var band = body.GetFace(added[0]);
        await Assert.That(band.SurfaceLabel is CylinderFaceLabel { Radius: 8 }).IsTrue();
        await Assert.That(band.Loops.Length).IsEqualTo(2);
        var opening = body.GetLoop(band.Loops[1]).Edges.ToArray();
        await Assert.That(opening.Length).IsEqualTo(2);
        var sides = opening.SelectMany(use => body.GetRadialEdgeUses(use.Edge).ToArray()).Select(use => use.Face)
            .Where(id => id != added[0]).Distinct().ToArray();
        await Assert.That(sides.Length).IsEqualTo(2);
        await Assert.That(sides.All(id => body.GetFace(id).SurfaceLabel is CylinderFaceLabel { Radius: 2 })).IsTrue();
        var flank = Enumerable.Range(0, body.Faces.Length).Select(i => new BrepFaceId(i))
            .Single(id => body.GetFace(id).SurfaceLabel is ConeFaceLabel);
        var baseRing = body.GetFaceEdgeIds(flank).ToArray().ToHashSet();
        await Assert.That(sides.All(id => body.GetFaceEdgeIds(id).ToArray().Any(baseRing.Contains))).IsTrue();
        foreach (var use in opening)
        {
            var joint = body.GetEdge(use.Edge);
            for (var i = 0; i <= 16; ++i)
            {
                var p = joint.Curve.Evaluate(joint.Interval.Evaluate(i / 16d));
                await Assert.That(Math.Abs(double.Hypot(p.X - 20, p.Y - 4) - 2)).IsLessThan(1e-6);
                await Assert.That(Math.Abs(double.Hypot(p.Y - 8, p.Z - 12) - 8)).IsLessThan(1e-6);
            }
        }
        var volume = body.GetVolume(1e-8);
        Console.WriteLine($"Conical boss in R8 round, measured volume {volume:R}, pinned {pinnedVolume:R}");
        await Assert.That(Math.Abs(volume - pinnedVolume)).IsLessThanOrEqualTo(1e-9 * pinnedVolume);
        foreach (var (point, material) in new[] {
            (new Point3d(20, 4, 19.8), true), (new Point3d(20, 4, 22.8), true),
            (new Point3d(17.8, 4, 19.8), false), (new Point3d(21.8, 4, 22.8), false) })
        {
            var owner = body.ClassifyPoint(point).Region;
            await Assert.That(owner.HasValue && body.GetRegion(owner.Value).IsVoid == !material).IsTrue();
        }
    }
}
