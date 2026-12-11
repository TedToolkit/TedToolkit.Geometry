// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the geometry of fork_eb883ad_keep_features.rs's pocket-and-boss work case.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class PairedRectangularRoundFeatureTests
{
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Two_separate_footprints_survive_the_same_round(bool addBossFirst)
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 40, 30, 20);
        var pocket = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(8, 2, 15)), 4, 4, 6);
        var boss = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(28, 2, 20)), 4, 4, 5);
        var src = addBossFirst ? Brep.Boolean(Brep.Boolean(box, boss, BrepBooleanOperation.Union), pocket, BrepBooleanOperation.Difference) :
            Brep.Boolean(Brep.Boolean(box, pocket, BrepBooleanOperation.Difference), boss, BrepBooleanOperation.Union);
        var record = BrepConverter.ToRecordWithRadialUses(src);
        var before = JsonSerializer.Serialize(record);
        var guide = src.ClosestEdgeTo(new(20, 0, 20))!.Value.Edge!.Value;
        var success = BrepOperations.TryRoundSelectedEdgesWithRefusal(record, [new(guide, 8)], out var result, out var made, out var refusal);
        await Assert.That(success).IsTrue();
        await Assert.That(refusal).IsNull();
        await Assert.That(made.Length).IsEqualTo(1);
        result!.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(result, true);
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(body.Faces.Length).IsEqualTo(17);
        await Assert.That(body.IsManifoldSolid && body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();
        const double wanted = 23549.896259768986 + 23389.896259952176 - 23450.619298757134;
        await Assert.That(body.GetVolume(1e-8)).IsEqualTo(wanted).Within(wanted * 1e-9);
        var band = body.GetFace(made[0]);
        await Assert.That(band.SurfaceLabel is CylinderFaceLabel { Radius: 8 }).IsTrue();
        await Assert.That(band.Loops.Length).IsEqualTo(3);
        var walls = new HashSet<BrepFaceId>();
        var footprints = new HashSet<int>();
        foreach (var loop in band.Loops.ToArray().Skip(1))
        {
            var edges = body.GetLoop(loop).Edges.ToArray();
            await Assert.That(edges.Length).IsEqualTo(4);
            var left = body.GetEdge(edges[0].Edge).Curve.Evaluate(body.GetEdge(edges[0].Edge).Interval.Midpoint).X < 20 ? 8 : 28;
            footprints.Add(left);
            foreach (var use in edges)
            {
                walls.Add(body.GetRadialEdgeUses(use.Edge).ToArray().Single(u => u.Face != made[0]).Face);
                var edge = body.GetEdge(use.Edge);
                foreach (var t in new[] { 0d, .25, .5, .75, 1d })
                {
                    var p = edge.Curve.Evaluate(edge.Interval.Evaluate(t));
                    await Assert.That(double.Hypot(p.Y - 8, p.Z - 12)).IsEqualTo(8).Within(1e-7);
                    var delta = Math.Min(Math.Min(Math.Abs(p.X - left), Math.Abs(p.X - left - 4)),
                        Math.Min(Math.Abs(p.Y - 2), Math.Abs(p.Y - 6)));
                    await Assert.That(delta).IsLessThan(1e-7);
                }
            }
        }
        await Assert.That(footprints.SetEquals([8, 28])).IsTrue();
        await Assert.That(walls.Count).IsEqualTo(8);
        await Assert.That(body.GetRegion(body.ClassifyPoint(new(10, 4, 17)).Region!.Value).IsVoid).IsTrue();
        await Assert.That(body.GetRegion(body.ClassifyPoint(new(30, 4, 22)).Region!.Value).IsVoid).IsFalse();
        await Assert.That(JsonSerializer.Serialize(record)).IsEqualTo(before);
    }

    [Test]
    public async Task Overlapping_footprints_do_not_form_the_two_independent_features()
    {
        var block = BrepPrimitives.CreateBox(Frame3d.Identity, 40, 30, 20);
        var pocket = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(8, 2, 15)), 4, 4, 6);
        var bridge = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(10, 4, 20)), 4, 4, 5);
        var src = Brep.Boolean(Brep.Boolean(block, pocket, BrepBooleanOperation.Difference), bridge, BrepBooleanOperation.Union);
        var guide = src.ClosestEdgeTo(new(20, 0, 20))!.Value.Edge!.Value;
        await Assert.That(src.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(src.RoundThroughPocketAndBoss(new(guide, 8), default, out _)).IsNull();
    }
}
