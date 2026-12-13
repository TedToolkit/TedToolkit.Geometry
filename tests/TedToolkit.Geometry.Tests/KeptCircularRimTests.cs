// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays fork_eb883ad_keep_features.rs::a_leaning_boss_clear_of_a_rim_round_is_left_alone (#16636).

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class KeptCircularRimTests
{
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task A_rim_round_retains_the_boss_inside_the_ring(bool upright)
    {
        var frame = Frame3d.Identity.Translate(new(8, 0, 10));
        var feature = upright ? BrepPrimitives.CreateCylinder(frame, 3, 4) : BrepPrimitives.CreateCone(frame, 3, 1.5, 4);
        var body = Brep.Boolean(BrepPrimitives.CreateCylinder(Frame3d.Identity, 20, 10), feature, BrepBooleanOperation.Union);
        var record = BrepConverter.ToRecordWithRadialUses(body);
        var selected = body.ClosestEdgeTo(new(0, 20, 10))!.Value.Edge!.Value;
        var attachment = Enumerable.Range(0, body.Faces.Length).Select(i => new BrepFaceId(i))
            .Single(face => body.GetFace(face).Loops.Length == 2);
        var foot = body.GetLoop(body.GetFace(attachment).Loops[1]).Edges[0].Edge;
        var wall = body.GetRadialEdgeUses(foot).ToArray().Single(use => use.Face != attachment).Face;
        var cap = body.Faces.ToArray().Select((face, i) => new BrepFaceId(i)).Single(id => id != wall &&
            body.GetFace(id).Surface.ControlPoints.ToArray().All(p => p.Z == 14));
        var ok = BrepOperations.TryRoundSelectedEdgesWithRefusal(record, [new(selected, 1.5)], out var result,
            out var bands, out var reason);
        await Assert.That(ok).IsTrue();
        await Assert.That(reason).IsNull();
        var restored = BrepConverter.ToKernel(result!, validateTopology: true);
        await Assert.That(restored.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(restored.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(restored.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((restored.Faces.Length, restored.Edges.Length, restored.Vertices.Length))
            .IsEqualTo((6, body.Edges.Length + 2, body.Vertices.Length + 1));
        var torus = (TorusFaceLabel)restored.GetFace(bands.Single()).SurfaceLabel!;
        await Assert.That((torus.MajorRadius, torus.MinorRadius)).IsEqualTo((18.5, 1.5));
        foreach (var id in new[] { wall, cap })
            await Assert.That(JsonSerializer.Serialize(result!.Faces[id.Index])).IsEqualTo(JsonSerializer.Serialize(record.Faces[id.Index]));
        var area = (1 - Math.PI / 4) * 1.5 * 1.5;
        var centroid = 20 - 1.5 * (10 - 3 * Math.PI) / (3 * (4 - Math.PI));
        var bossVolume = upright ? Math.PI * 9 * 4 : Math.PI * 4 / 3 * (9 + 4.5 + 2.25);
        var expected = Math.PI * 400 * 10 + bossVolume - 2 * Math.PI * centroid * area;
        await Assert.That(restored.GetVolume(1e-8)).IsEqualTo(expected).Within(1e-6 * expected);
    }

    [Test]
    [Arguments(16.499, 0d)]
    [Arguments(0d, 16.499)]
    public async Task The_complete_conical_boss_is_retained_across_a_thousandth_of_rim_clearance(double x, double y)
    {
        var cone = BrepPrimitives.CreateCone(Frame3d.Identity.Translate(new(x, y, 10)), 2, 1, 4);
        var stock = Brep.Boolean(BrepPrimitives.CreateCylinder(Frame3d.Identity, 20, 10), cone, BrepBooleanOperation.Union);
        var source = BrepConverter.ToRecordWithRadialUses(stock);
        var before = JsonSerializer.Serialize(source);
        var selected = stock.ClosestEdgeTo(new(0, 20, 10))!.Value.Edge!.Value;
        var success = BrepOperations.TryRoundSelectedEdgesWithRefusal(source, [new(selected, 1.5)], out var result,
            out var bands, out var refusal);
        await Assert.That(success).IsTrue();
        await Assert.That(refusal).IsNull();
        await Assert.That(bands.Length).IsEqualTo(1);
        result!.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(result, validateTopology: true);
        await Assert.That(body.Faces.Length).IsEqualTo(6);
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(body.IsManifoldSolid && body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(body.GetFace(bands[0]).SurfaceLabel is TorusFaceLabel { MajorRadius: 18.5, MinorRadius: 1.5 }).IsTrue();
        var wall = Enumerable.Range(0, stock.Faces.Length).Select(i => new BrepFaceId(i)).Single(id => stock.GetFace(id).SurfaceLabel is ConeFaceLabel);
        var cap = stock.FindFace(new(x, y, 14))!.Value;
        foreach (var f in new[] { wall, cap })
        {
            await Assert.That(JsonSerializer.Serialize(result.Faces[f.Index])).IsEqualTo(JsonSerializer.Serialize(source.Faces[f.Index]));
            foreach (var loop in stock.GetFace(f).Loops.ToArray())
                await Assert.That(JsonSerializer.Serialize(result.Loops[loop.Index])).IsEqualTo(JsonSerializer.Serialize(source.Loops[loop.Index]));
        }
        var area = (1 - Math.PI / 4) * 1.5 * 1.5;
        var centroid = 20 - 1.5 * (10 - 3 * Math.PI) / (3 * (4 - Math.PI));
        var volume = Math.PI * 400 * 10 + Math.PI * 4 / 3 * 7 - 2 * Math.PI * centroid * area;
        await Assert.That(body.GetVolume(1e-8)).IsEqualTo(volume).Within(1e-9 * volume);
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(before);
    }

    [Test]
    [Arguments(17d, 0d, true)]
    [Arguments(0d, 17d, true)]
    [Arguments(16.501, 0d, true)]
    [Arguments(16.499, 0d, false)]
    [Arguments(16.5, 0d, false)]
    public async Task The_circular_rail_reports_when_it_crosses_into_the_material_of_a_conical_boss(double x, double y, bool crosses)
    {
        var boss = BrepPrimitives.CreateCone(Frame3d.Identity.Translate(new(x, y, 10)), 2, 1, 4);
        var stock = Brep.Boolean(BrepPrimitives.CreateCylinder(Frame3d.Identity, 20, 10), boss, BrepBooleanOperation.Union);
        var source = BrepConverter.ToRecordWithRadialUses(stock);
        var before = JsonSerializer.Serialize(source);
        var edge = stock.ClosestEdgeTo(new(0, 20, 10))!.Value.Edge!.Value;
        var ok = BrepOperations.TryRoundSelectedEdgesWithRefusal(source, [new(edge, 1.5)], out var body, out var bands, out var reason);
        await Assert.That(reason is BrepSelectedRoundRefusal.RoundIntoMaterial).IsEqualTo(crosses);
        if (crosses)
        {
            await Assert.That(ok).IsFalse();
            await Assert.That(body).IsNull();
            await Assert.That(bands.IsEmpty).IsTrue();
            var top = stock.GetRadialEdgeUses(edge).ToArray().Single(u => stock.GetFace(u.Face).Loops.Length == 2).Face;
            var wall = Enumerable.Range(0, stock.Faces.Length).Select(i => new BrepFaceId(i))
                .Single(f => stock.GetFace(f).SurfaceLabel is ConeFaceLabel);
            await Assert.That(reason).IsEqualTo(new BrepSelectedRoundRefusal.RoundIntoMaterial(edge, top, wall));
        }
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(before);
    }
}
