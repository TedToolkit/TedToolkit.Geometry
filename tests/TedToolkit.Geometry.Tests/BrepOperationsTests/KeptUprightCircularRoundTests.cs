// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays fork_eb883ad_keep_features.rs::{the_boss_in_the_band_is_kept,the_hole_in_the_band_is_kept}.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class KeptUprightCircularRoundTests
{
    [Test]
    [Arguments(true, 23528.165493405155)]
    [Arguments(false, 23402.501787261564)]
    public async Task All_of_the_upright_circular_wall_meets_the_round(bool boss, double nativeVolume)
    {
        var stock = BrepPrimitives.CreateBox(Frame3d.Identity, 40, 30, 20);
        var tool = BrepPrimitives.CreateCylinder(Frame3d.Identity.Translate(new(20, 4, boss ? 20 : 15)), 2, boss ? 5 : 6);
        var src = Brep.Boolean(stock, tool, boss ? BrepBooleanOperation.Union : BrepBooleanOperation.Difference);
        var record = BrepConverter.ToRecordWithRadialUses(src);
        var before = JsonSerializer.Serialize(record);
        var edge = src.ClosestEdgeTo(new(20, 0, 20))!.Value.Edge!.Value;
        var ok = BrepOperations.TryRoundSelectedEdgesWithRefusal(record, [new(edge, 8)], out var result,
            out var builtFaces, out var refusal);
        await Assert.That(ok).IsTrue();
        await Assert.That(refusal).IsNull();
        await Assert.That(builtFaces.Length).IsEqualTo(1);
        result!.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(result, validateTopology: true);
        await Assert.That(body.Faces.Length).IsEqualTo(9);
        await Assert.That(body.IsManifoldSolid && body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(body.GetVolume(1e-8)).IsEqualTo(nativeVolume).Within(1e-9 * nativeVolume);
        var band = body.GetFace(builtFaces[0]);
        await Assert.That(band.SurfaceLabel is CylinderFaceLabel { Radius: 8 }).IsTrue();
        await Assert.That(band.Loops.Length).IsEqualTo(2);
        var totalAngle = 0d;
        var rim = body.GetLoop(band.Loops[1]).Edges.ToArray();
        await Assert.That(rim.Length).IsEqualTo(2);
        foreach (var use in rim)
        {
            var other = body.GetRadialEdgeUses(use.Edge).ToArray().Single(u => u.Face != builtFaces[0]);
            await Assert.That(body.GetFace(other.Face).SurfaceLabel is CylinderFaceLabel { Radius: 2 }).IsTrue();
            var crease = body.GetEdge(use.Edge);
            var last = 0d;
            var turn = 0d;
            for (var i = 0; i <= 256; i++)
            {
                var p = crease.Curve.Evaluate(crease.Interval.Evaluate(i / 256d));
                await Assert.That(Math.Abs(double.Hypot(p.X - 20, p.Y - 4) - 2)).IsLessThan(1e-6);
                await Assert.That(Math.Abs(double.Hypot(p.Y - 8, p.Z - 12) - 8)).IsLessThan(1e-6);
                var angle = Math.Atan2(p.Y - 4, p.X - 20);
                if (i != 0) turn += Math.IEEERemainder(angle - last, Math.Tau);
                last = angle;
            }
            totalAngle += Math.Abs(turn);
        }
        await Assert.That(totalAngle).IsEqualTo(Math.Tau).Within(1e-8);
        var region = body.ClassifyPoint(new(20, 4, boss ? 22 : 17)).Region;
        await Assert.That(region.HasValue && body.GetRegion(region.Value).IsVoid == !boss).IsTrue();
        await Assert.That(JsonSerializer.Serialize(record)).IsEqualTo(before);
    }
}
