// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Ports fork_eb883ad_keep_features.rs::prisms_keep_their_pinned_volumes.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class KeptRectangularRoundFeatureTests
{
    [Test]
    [Arguments(true, 23549.896260150133)]
    [Arguments(false, 23389.896260150133)]
    public async Task Complete_rectangular_feature_walls_reach_the_round(bool boss, double nativeVolume)
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 40, 30, 20);
        var tool = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(18, 2, boss ? 20 : 15)), 4, 4, boss ? 5 : 6);
        var stock = Brep.Boolean(box, tool, boss ? BrepBooleanOperation.Union : BrepBooleanOperation.Difference);
        var source = BrepConverter.ToRecordWithRadialUses(stock);
        var before = JsonSerializer.Serialize(source);
        var edge = stock.ClosestEdgeTo(new(5, 0, 20))!.Value.Edge!.Value;
        var ok = BrepOperations.TryRoundSelectedEdgesWithRefusal(source, [new(edge, 8)], out var result, out var faces, out var reason);
        await Assert.That(ok).IsTrue();
        await Assert.That(reason).IsNull();
        await Assert.That(faces.Length).IsEqualTo(1);
        result!.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(result, validateTopology: true);
        await Assert.That(body.Faces.Length).IsEqualTo(12);
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(body.IsManifoldSolid && body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(Math.Abs(body.GetVolume(1e-8) - nativeVolume)).IsLessThan(1e-5);
        var face = body.GetFace(faces[0]);
        await Assert.That(face.SurfaceLabel is CylinderFaceLabel { Radius: 8 }).IsTrue();
        await Assert.That(face.Loops.Length).IsEqualTo(2);
        var crease = body.GetLoop(face.Loops[1]).Edges.ToArray();
        await Assert.That(crease.Length).IsEqualTo(4);
        var walls = new HashSet<BrepFaceId>();
        foreach (var use in crease)
        {
            var near = body.GetRadialEdgeUses(use.Edge).ToArray().Single(u => u.Face != faces[0]);
            walls.Add(near.Face);
            var curve = body.GetEdge(use.Edge);
            foreach (var fraction in new[] { 0d, .25, .5, .75, 1d })
            {
                var p = curve.Curve.Evaluate(curve.Interval.Evaluate(fraction));
                await Assert.That(Math.Abs(double.Hypot(p.Y - 8, p.Z - 12) - 8)).IsLessThan(1e-7);
                var side = Math.Min(Math.Min(Math.Abs(p.X - 18), Math.Abs(p.X - 22)),
                    Math.Min(Math.Abs(p.Y - 2), Math.Abs(p.Y - 6)));
                await Assert.That(side).IsLessThan(1e-7);
            }
        }
        await Assert.That(walls.Count).IsEqualTo(4);
        var inside = body.ClassifyPoint(new(20, 4, boss ? 22 : 17)).Region;
        await Assert.That(inside.HasValue && body.GetRegion(inside.Value).IsVoid == !boss).IsTrue();
        // Exact contact with the far footprint edge has no finite roof-side wall segment.
        await Assert.That(stock.RoundThroughRectangularFeature(new(edge, 6), default, out _)).IsNull();
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(before);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Only_the_blind_pocket_can_cross_the_contact_line(bool boss)
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 40, 30, 20);
        var tool = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(18, 6, boss ? 20 : 15)), 4, 4, boss ? 5 : 6);
        var stock = Brep.Boolean(box, tool, boss ? BrepBooleanOperation.Union : BrepBooleanOperation.Difference);
        var src = BrepConverter.ToRecordWithRadialUses(stock);
        var before = JsonSerializer.Serialize(src);
        var edge = stock.ClosestEdgeTo(new(5, 0, 20))!.Value.Edge!.Value;
        var success = BrepOperations.TryRoundSelectedEdgesWithRefusal(src, [new(edge, 8)], out var result, out var faces, out _);
        await Assert.That(success).IsEqualTo(!boss);
        await Assert.That(JsonSerializer.Serialize(src)).IsEqualTo(before);
        if (boss)
        {
            await Assert.That(result).IsNull();
            await Assert.That(faces.IsEmpty).IsTrue();
            return;
        }
        result!.ValidateTopology(requireMatchingTrimParameters: true);
        var joined = BrepConverter.ToKernel(result, validateTopology: true);
        await Assert.That(joined.IsManifoldSolid && joined.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(joined.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(joined.Faces.Length).IsEqualTo(12);
        const double pinned = 23371.292358869621;
        await Assert.That(joined.GetVolume(1e-8)).IsEqualTo(pinned).Within(1e-9 * pinned);
        var band = faces.Single();
        var roof = joined.FindFace(new(20, 16, 20))!.Value;
        await Assert.That(joined.GetFace(band).SurfaceLabel is CylinderFaceLabel { Radius: 8 }).IsTrue();
        var supportEdges = new List<HashSet<BrepFaceId>>();
        foreach (var support in new[] { roof, band })
        {
            var walls = new HashSet<BrepFaceId>();
            foreach (var id in joined.GetFaceEdgeIds(support))
            {
                var e = joined.GetEdge(id);
                var p = e.Curve.Evaluate(e.Interval.Midpoint);
                if (p.X < 18 - 1e-7 || p.X > 22 + 1e-7 || p.Y < 6 - 1e-7 || p.Y > 10 + 1e-7) continue;
                var wall = joined.GetRadialEdgeUses(id).ToArray().Single(u => u.Face != support).Face;
                walls.Add(wall);
                for (var i = 0; i <= 8; ++i)
                {
                    p = e.Curve.Evaluate(e.Interval.Evaluate(i / 8d));
                    var gap = support == roof ? p.Z - 20 : double.Hypot(p.Y - 8, p.Z - 12) - 8;
                    await Assert.That(Math.Abs(gap)).IsLessThan(1e-7);
                    var side = Math.Min(Math.Min(Math.Abs(p.X - 18), Math.Abs(p.X - 22)),
                        Math.Min(Math.Abs(p.Y - 6), Math.Abs(p.Y - 10)));
                    await Assert.That(side).IsLessThan(1e-7);
                }
            }
            await Assert.That(walls.Count).IsEqualTo(3);
            supportEdges.Add(walls);
        }
        await Assert.That(supportEdges[0].Intersect(supportEdges[1]).Count()).IsEqualTo(2);
        var sample = joined.ClassifyPoint(new(20, 8, 17)).Region;
        await Assert.That(sample.HasValue && joined.GetRegion(sample.Value).IsVoid).IsTrue();
    }
}
