// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class ConcaveLPrismAllRoundTests
{
    private const double Reach = 1e-8;

    /// <summary>Rounds every edge of the pinned L-prism, including both reflex cap corners, in a strict exchanged solid.</summary>
    [Test]
    public async Task Should_round_the_native_concave_l_prism_on_all_eighteen_edges()
    {
        var source = CreateStock();
        var snapshot = JsonSerializer.Serialize(source);
        var selections = Enumerable.Range(0, source.Edges.Length).Reverse().Select(i => new BrepEdgeRound(new(i), 1)).ToArray();
        var accepted = BrepOperations.TryRoundSelectedEdges(source, selections, out var result, out var faces);
        await Assert.That(accepted).IsTrue();
        var portable = result!;
        portable.ValidateTopology(requireMatchingTrimParameters: true);
        var solid = BrepConverter.ToKernel(portable, validateTopology: true);
        await Assert.That(solid.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(solid.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(solid.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((solid.Faces.Length, solid.Edges.Length, solid.Vertices.Length)).IsEqualTo((38, 74, 38));
        await Assert.That(faces.Select(id => id.Index).SequenceEqual(Enumerable.Range(8, 30))).IsTrue();

        // source-box-difference-all-edges, solidcore/crates/goldens/expected/blend.fillet_executive_p3.jsonl:587.
        await Assert.That(solid.GetSurfaceArea(Reach)).IsEqualTo(1305.1793138384883).Within(1e-6);
        await Assert.That(solid.GetVolume(Reach)).IsEqualTo(2958.787298549415).Within(1e-6);
        await Assert.That(faces.Count(id => solid.GetFace(id).SurfaceLabel is CylinderFaceLabel { Radius: 1 })).IsEqualTo(18);
        await Assert.That(faces.Count(id => solid.GetFace(id).SurfaceLabel is BallPatchLabel { Radius: 1 })).IsEqualTo(10);
        var tori = faces.Select(id => solid.GetFace(id).SurfaceLabel).OfType<TorusFaceLabel>()
            .OrderBy(torus => torus.Frame.Origin.Z).ToArray();
        await Assert.That(tori.Length).IsEqualTo(2);
        await Assert.That(tori[0].Frame.Origin.OffsetFrom(new(11, 11, 1)).Length).IsLessThan(Reach);
        await Assert.That(tori[1].Frame.Origin.OffsetFrom(new(11, 11, 9)).Length).IsLessThan(Reach);
        await Assert.That(tori.All(torus => torus.MajorRadius == 2 && torus.MinorRadius == 1)).IsTrue();
        for (var i = 0; i < source.Faces.Length; i++)
        {
            await Assert.That(JsonSerializer.Serialize(portable.Faces[i] with { Loops = [] }))
                .IsEqualTo(JsonSerializer.Serialize(source.Faces[i] with { Loops = [] }));
        }
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(snapshot);
    }

    /// <summary>Refuses incomplete, unequal, and colliding selections without changing the stock.</summary>
    [Test]
    public async Task Should_refuse_selections_outside_the_uniform_whole_prism_case()
    {
        var source = CreateStock();
        var snapshot = JsonSerializer.Serialize(source);
        await AssertRefused([.. Enumerable.Range(0, 17).Select(i => new BrepEdgeRound(new(i), 1))]);
        await AssertRefused([.. Enumerable.Range(0, 18).Select(i => new BrepEdgeRound(new(i), i == 17 ? 2 : 1))]);
        await AssertRefused([.. Enumerable.Range(0, 18).Select(i => new BrepEdgeRound(new(i), 5))]);
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(snapshot);

        async Task AssertRefused(BrepEdgeRound[] selection)
        {
            var accepted = BrepOperations.TryRoundSelectedEdges(source, selection, out var rounded, out var made);
            await Assert.That(accepted).IsFalse();
            await Assert.That(rounded).IsNull();
            await Assert.That(made.IsEmpty).IsTrue();
        }
    }

    private static BrepRecord CreateStock()
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 20, 20, 10);
        var tool = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(10, 10, -1)), 20, 20, 12);
        return BrepConverter.ToRecordWithRadialUses(Brep.Boolean(box, tool, BrepBooleanOperation.Difference));
    }
}
