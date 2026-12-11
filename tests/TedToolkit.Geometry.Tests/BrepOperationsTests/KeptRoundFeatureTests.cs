// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays fork_eb883ad_keep_features.rs and issue_2715_refused_fillet_keeps_geometry.rs.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class KeptRoundFeatureTests
{
    [Test]
    [Arguments(1.732, true)]
    [Arguments(1d, true)]
    [Arguments(2.9, false)]
    public async Task A_round_reaching_a_conical_boss_observes_the_native_wall_tilt(double height, bool tooSteep)
    {
        var stock = BrepPrimitives.CreateBox(Frame3d.Identity, 40, 30, 20);
        var boss = BrepPrimitives.CreateCone(Frame3d.Identity.Translate(new(20, 4, 20)), 2, 1, height);
        var body = Brep.Boolean(stock, boss, BrepBooleanOperation.Union);
        var record = BrepConverter.ToRecordWithRadialUses(body);
        var before = JsonSerializer.Serialize(record);
        var selected = body.ClosestEdgeTo(new(5, 0, 20))!.Value.Edge!.Value;
        var support = body.GetRadialEdgeUses(selected).ToArray().Single(use => body.GetFace(use.Face).Loops.Length == 2).Face;
        var wall = Enumerable.Range(0, body.Faces.Length).Select(i => new BrepFaceId(i))
            .Single(id => body.GetFace(id).SurfaceLabel is ConeFaceLabel);
        var ok = BrepOperations.TryRoundSelectedEdgesWithRefusal(record, [new(selected, 8)], out var result,
            out var faces, out var reason);
        await Assert.That(reason is BrepSelectedRoundRefusal.WallsNotUpright).IsEqualTo(tooSteep);
        if (tooSteep)
        {
            await Assert.That(ok).IsFalse();
            await Assert.That(result).IsNull();
            await Assert.That(faces.IsEmpty).IsTrue();
            var refusal = (BrepSelectedRoundRefusal.WallsNotUpright)reason!;
            await Assert.That((refusal.Edge, refusal.Support, refusal.Wall)).IsEqualTo((selected, support, wall));
            // The same steep wall starts two units from the requested edge and a 1.9 band misses it.
            _ = BrepOperations.TryRoundSelectedEdgesWithRefusal(record, [new(selected, 1.9)], out _, out _, out var clear);
            await Assert.That(clear is BrepSelectedRoundRefusal.WallsNotUpright).IsFalse();
        }
        await Assert.That(JsonSerializer.Serialize(record)).IsEqualTo(before);
    }
}
