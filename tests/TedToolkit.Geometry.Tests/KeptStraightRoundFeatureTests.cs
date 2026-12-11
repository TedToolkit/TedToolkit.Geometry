// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays fork_eb883ad_keep_features.rs::a_band_short_of_the_feature_leaves_it.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class KeptStraightRoundFeatureTests
{
    [Test]
    [Arguments(true)]
    [Arguments(false)]
    public async Task A_straight_round_stops_short_of_a_circular_boss_or_blind_hole(bool boss)
    {
        const double radius = 1.9;
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 40, 30, 20);
        var feature = BrepPrimitives.CreateCylinder(Frame3d.Identity.Translate(new(20, 4, boss ? 20 : 15)), 2, boss ? 5 : 6);
        var stock = Brep.Boolean(box, feature, boss ? BrepBooleanOperation.Union : BrepBooleanOperation.Difference);
        var record = BrepConverter.ToRecordWithRadialUses(stock);
        var before = JsonSerializer.Serialize(record);
        var edge = stock.ClosestEdgeTo(new(20, 0, 20))!.Value.Edge!.Value;
        var ok = BrepOperations.TryRoundSelectedEdgesWithRefusal(record, [new(edge, radius)], out var result,
            out var faces, out var reason);
        await Assert.That(ok).IsTrue();
        await Assert.That(reason).IsNull();
        await Assert.That(faces.Length).IsEqualTo(1);
        result!.ValidateTopology(requireMatchingTrimParameters: true);
        var solid = BrepConverter.ToKernel(result, validateTopology: true);
        await Assert.That(solid.Faces.Length).IsEqualTo(9);
        await Assert.That(solid.GetFace(faces[0]).SurfaceLabel is CylinderFaceLabel { Radius: radius }).IsTrue();
        await Assert.That(solid.CheckBrep(BrepValidationLevel.Full).IsValid && solid.IsManifoldSolid).IsTrue();
        await Assert.That(solid.CheckOutwardSolid().IsOutward).IsTrue();
        var expected = 24000 + (boss ? 1 : -1) * Math.PI * 4 * 5 - 40 * radius * radius * (1 - Math.PI / 4);
        await Assert.That(Math.Abs(solid.GetVolume(1e-8) - expected)).IsLessThan(1e-9 * expected);
        var wall = Enumerable.Range(0, solid.Faces.Length).Select(i => new BrepFaceId(i))
            .Single(id => solid.GetFace(id).SurfaceLabel is CylinderFaceLabel { Radius: 2 });
        var bandEdges = solid.GetFaceEdgeIds(faces[0]).ToArray().ToHashSet();
        await Assert.That(solid.GetFaceEdgeIds(wall).ToArray().Any(bandEdges.Contains)).IsFalse();
        var centre = solid.ClassifyPoint(new(20, 4, boss ? 22 : 18)).Region;
        await Assert.That(centre.HasValue && solid.GetRegion(centre.Value).IsVoid == !boss).IsTrue();
        // At exact contact the disjoint-footprint merge is inapplicable.
        await Assert.That(BrepOperations.TryRoundEdgePiecewise(record, new(edge, 2), out _, out _, out _)).IsFalse();
        await Assert.That(JsonSerializer.Serialize(record)).IsEqualTo(before);
    }
}
