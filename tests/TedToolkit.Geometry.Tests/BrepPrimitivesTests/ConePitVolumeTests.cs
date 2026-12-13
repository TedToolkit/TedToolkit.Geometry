// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays cone_pit_volume_at_the_default_accuracy_is_converged in fork_eb883ad_keep_features.rs.

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class ConePitVolumeTests
{
    [Test]
    public async Task The_conical_pocket_crossing_a_round_converges_at_default_accuracy()
    {
        var block = BrepPrimitives.CreateBox(Frame3d.Identity, 40, 30, 20);
        var edge = block.ClosestEdgeTo(new(20, 0, 20))!.Value.Edge!.Value;
        await Assert.That(ExactRoundBuilder.TryRoundEdges(block, [edge], 8, out var round)).IsTrue();
        var tool = BrepPrimitives.CreateCone(Frame3d.Identity.Translate(new(20, 4, 15)), 1, 2, 5.5);
        var body = Brep.Boolean(round!, tool, BrepBooleanOperation.Difference);
        await Assert.That(body.Faces.Length).IsEqualTo(9);
        var usual = body.GetVolume(1e-7);
        var tight = body.GetVolume(1e-12);
        var nu = (body.Faces.Length - 1) * Math.ScaleB(1d, -53);
        var roundingBound = nu / (1 - nu) * Math.Abs(tight);
        await Assert.That(Math.Abs(usual - tight)).IsLessThanOrEqualTo(roundingBound);
        await Assert.That(tight).IsEqualTo(23427.54082790698).Within(1e-14 * tight);
    }
}
