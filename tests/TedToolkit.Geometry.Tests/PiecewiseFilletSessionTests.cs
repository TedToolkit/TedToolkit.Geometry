// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays session/piecewise.rs::piecewise_merge_fillets_one_box_edge.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class PiecewiseFilletSessionTests
{
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task The_piecewise_session_merges_the_fillet_sheet_and_restores_the_material_region(bool otherGuide)
    {
        var stock = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 20, 30);
        var id = otherGuide ? stock.ClosestEdgeTo(new(5, 20, 30))!.Value.Edge!.Value : new BrepEdgeId(0);
        var record = BrepConverter.ToRecordWithRadialUses(stock);
        var before = JsonSerializer.Serialize(record);
        var ok = BrepOperations.TryRoundEdgePiecewise(record, new(id, .5), out var rounded, out var added, out var failure);
        await Assert.That(ok).IsTrue();
        await Assert.That(failure).IsNull();
        var result = BrepConverter.ToKernel(rounded!, validateTopology: true);
        await Assert.That(result.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(result.IsManifoldSolid).IsTrue();
        await Assert.That(result.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(result.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(result.Faces.Length).IsEqualTo(7);
        var label = (CylinderFaceLabel)result.GetFace(added).SurfaceLabel!;
        await Assert.That(label.Radius).IsEqualTo(.5);
        await Assert.That(result.GetVolume(1e-8)).IsEqualTo(6000 - (otherGuide ? 10 : 20) * .25 * (1 - Math.PI / 4)).Within(1e-6);
        await Assert.That(JsonSerializer.Serialize(record)).IsEqualTo(before);
    }

    [Test]
    public async Task Missing_support_is_reported_at_the_source_face_and_an_oversize_round_returns_no_result()
    {
        var record = BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreateBox(Frame3d.Identity, 10, 20, 30));
        var missing = record with { Faces = record.Faces.SetItem(3, record.Faces[3] with { Surface = null, Plane = null }) };
        await Assert.That(BrepOperations.TryRoundEdgePiecewise(missing, new(new(0), .5), out var result, out _, out var failure)).IsFalse();
        await Assert.That(result).IsNull();
        await Assert.That(failure!.Face).IsEqualTo(new BrepFaceId(3));
        await Assert.That(BrepOperations.TryRoundEdgePiecewise(record, new(new(0), 30), out result, out _, out failure)).IsFalse();
        await Assert.That(result).IsNull();
        await Assert.That(failure).IsNull();
    }
}
