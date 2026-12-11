// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays fork_eb883ad_keep_features.rs::cones_keep_their_pinned_volumes.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class ConicalPitInRoundBandTests
{
    [Test]
    public async Task A_circular_round_retrims_the_existing_widening_blind_hole()
    {
        var blank = BrepPrimitives.CreateBox(Frame3d.Identity, 40, 30, 20);
        var tool = BrepPrimitives.CreateCone(Frame3d.Identity.Translate(new(20, 4, 15)), 1, 2, 5.5);
        var drilled = Brep.Boolean(blank, tool, BrepBooleanOperation.Difference);
        var edge = drilled.ClosestEdgeTo(new(20, 0, 20))!.Value.Edge!.Value;
        var ok = BrepOperations.TryRoundSelectedEdgesWithRefusal(BrepConverter.ToRecordWithRadialUses(drilled),
            [new(edge, 8)], out var record, out var added, out var refusal);
        await Assert.That(ok).IsTrue();
        await Assert.That(refusal).IsNull();
        await Assert.That(added.Length).IsEqualTo(1);
        record!.ValidateTopology(requireMatchingTrimParameters: true);
        var cut = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(cut.Faces.Length).IsEqualTo(9);
        await Assert.That(cut.IsManifoldSolid && cut.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(cut.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(cut.GetMaterialCensus()).IsEqualTo((1, 0));
        var band = cut.GetFace(added[0]);
        await Assert.That(band.SurfaceLabel is CylinderFaceLabel { Radius: 8 }).IsTrue();
        await Assert.That(band.Loops.Length).IsEqualTo(2);
        var seam = cut.GetLoop(band.Loops[1]).Edges.ToArray().Single().Edge;
        var wallId = cut.GetRadialEdgeUses(seam).ToArray().Single(use => use.Face != added[0]).Face;
        var wall = cut.GetFace(wallId);
        var originalCone = drilled.Faces.ToArray().Select(f => f.SurfaceLabel).OfType<ConeFaceLabel>().Single();
        await Assert.That(wall.SurfaceLabel is ConeFaceLabel retained && retained == originalCone).IsTrue();
        var section = cut.GetEdge(seam);
        await Assert.That(section.StartVertex.HasValue && section.StartVertex == section.EndVertex).IsTrue();
        for (var i = 0; i <= 32; i++)
        {
            var p = section.Curve.Evaluate(section.Interval.Evaluate(i / 32d));
            var distanceToAxis = double.Hypot(p.X - 20, p.Y - 4);
            await Assert.That(Math.Abs(distanceToAxis - (1 + (p.Z - 15) / 5.5))).IsLessThan(1e-5);
            await Assert.That(Math.Abs(double.Hypot(p.Y - 8, p.Z - 12) - 8)).IsLessThan(1e-5);
        }
        var floor = cut.GetFaceEdgeIds(wallId).SelectMany(id => cut.GetRadialEdgeUses(id).ToArray())
            .Select(use => use.Face).Distinct().Single(id => id != wallId && id != added[0]);
        await Assert.That(cut.GetFace(floor).Surface.ControlPoints.ToArray().All(p => p.Z == 15)).IsTrue();
        foreach (var (sample, isVoid) in new[] { (new Point3d(20, 4, 16), true), (new Point3d(20, 4, 14.9), false),
            (new Point3d(22.1, 4, 17), false), (new Point3d(20, 4, 19.8), true) })
        {
            var region = cut.ClassifyPoint(sample).Region;
            await Assert.That(region.HasValue && cut.GetRegion(region.Value).IsVoid == isVoid).IsTrue();
        }
        const double expected = 23427.54082790698;
        var volume = cut.GetVolume(1e-8);
        Console.WriteLine($"Conical pit in R8 round, measured volume {volume:R}, pinned {expected:R}");
        await Assert.That(Math.Abs(volume - expected)).IsLessThanOrEqualTo(1e-9 * expected);
    }
}
