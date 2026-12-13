// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays solidcore-ops/tests/blend.rs::a_round_meeting_a_short_rib_s_end_reads_back.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Tests.BrepOperationsTests.NativeShortRibFrustumUnionTests;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class NativeShortRibMeetingRoundTests
{
    [Test]
    public async Task Three_real_meeting_guides_should_retain_both_supports_and_accept_the_independent_rim_after_readback()
    {
        var native = Stock();
        var source = ReadStrict(native);
        var snapshot = JsonSerializer.Serialize(native);
        var root = Pick(source, new(18, 28.5, 0));
        var low = Pick(source, new(22.6854285, 29.508814, -3.101501));
        var high = Pick(source, new(22.6854285, 29.508814, 3.101501));
        BrepEdgeId[] guides = [root, low, high];
        await Assert.That(guides.Select(e => e.Index).SequenceEqual([9, 5, 8])).IsTrue();
        if (!ExactRoundBuilder.TryInsertOpenRounds(source, guides, 2, out var kernel, out var faces))
            throw new InvalidOperationException("The two non-tangent ends must share a trimmed mitre with the root arc.");
        var requests = guides.Select(e => new BrepEdgeRound(e, 2)).ToArray();
        if (!BrepOperations.TryRoundSelectedEdgesWithRefusal(native, requests, out var next, out var portableFaces, out var refused) ||
            next is null)
            throw new InvalidOperationException("The portable kernel rejected the unchanged native selection.");
        await Assert.That(refused).IsNull();
        await Assert.That(portableFaces.SequenceEqual(faces)).IsTrue();
        await Assert.That(JsonSerializer.Serialize(next)).IsEqualTo(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(kernel)));
        var restored = ReadStrict(next);
        await Assert.That((restored.Faces.Length, restored.Edges.Length, restored.Vertices.Length, restored.Loops.Length))
            .IsEqualTo((10, 21, 14, 11));
        await Assert.That(restored.IsManifoldSolid && restored.GetMaterialCensus() == (1, 0)).IsTrue();
        await Assert.That(restored.CheckBrep(BrepValidationLevel.Full).IsValid && restored.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(faces.Select(f => f.Index).SequenceEqual([7, 8, 9])).IsTrue();
        foreach (var id in faces)
        {
            var face = restored.GetFace(id);
            if (face.SurfaceLabel is not ExactRoundFaceLabel { Radius: 2 } label)
                throw new InvalidOperationException("Strict readback lost a circular or rational conic canal.");
            await Assert.That(label.Class).IsEqualTo(id.Index == 7 ? ExactRoundClass.Circle : ExactRoundClass.Conic);
            await Assert.That(label.First.Kind).IsEqualTo(BlendSupportKind.Cone);
            await Assert.That(label.Second.Kind).IsEqualTo(id.Index == 7 ? BlendSupportKind.Cone : BlendSupportKind.Plane);
            await Assert.That(ExactRoundBuilder.CertifyExactRoundForm(label, face.NurbsForm)).IsTrue();
            await Assert.That(ExactRoundBuilder.CertifyExactRoundForm(label with { Second = label.Second with
                { CenterOffset = -label.Second.CenterOffset } }, face.NurbsForm)).IsFalse();
        }
        foreach (var i in Enumerable.Range(3, 18))
            await Assert.That(restored.TryBoundShortRibMeetingTrim(new(i), 1e-8, out var gap, default) && gap <= 1e-8).IsTrue();
        foreach (var i in new[] { 3, 4, 6, 7 })
        {
            var old = native.Edges[i];
            var held = next.Edges[i];
            await Assert.That(JsonSerializer.Serialize(held.Curve)).IsEqualTo(JsonSerializer.Serialize(old.Curve));
            await Assert.That(held.Start >= old.Start && held.End <= old.End && held.End - held.Start < old.End - old.Start).IsTrue();
        }
        var volume = restored.GetVolume(1e-9);
        await Assert.That(double.IsFinite(volume) && volume > 0).IsTrue();
        var rim = Pick(restored, new(0, 24, 0));
        if (!BrepOperations.TryRoundSelectedEdgesWithRefusal(next, [new(rim, 2)], out var record, out var added, out _) || record is null)
            throw new InvalidOperationException("The independent frustum rim must still accept its selected round after strict readback.");
        var final = ReadStrict(record);
        await Assert.That(added.Length).IsEqualTo(1);
        await Assert.That(final.CheckBrep(BrepValidationLevel.Full).IsValid && final.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(final.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(source))).IsEqualTo(snapshot);
    }

    [Test]
    public async Task An_attributed_meeting_vertex_should_refuse_the_selection_atomically()
    {
        var stock = Stock();
        var input = stock with { Vertices = stock.Vertices.SetItem(2, stock.Vertices[2] with { MassAttribute = new MassAttributeRecord(2, .1) }) };
        var snapshot = JsonSerializer.Serialize(input);
        var source = ReadStrict(input);
        BrepEdgeId[] edges = [new(9), new(5), new(8)];
        await Assert.That(ExactRoundBuilder.TryInsertOpenRounds(source, edges, 2, out var core, out var faces)).IsFalse();
        await Assert.That(core).IsNull();
        await Assert.That(faces.Count).IsEqualTo(0);
        await Assert.That(BrepOperations.TryRoundSelectedEdgesWithRefusal(input, edges.Select(e => new BrepEdgeRound(e, 2)).ToArray(),
            out var portable, out var added, out _)).IsFalse();
        await Assert.That(portable).IsNull();
        await Assert.That(added.IsEmpty).IsTrue();
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(snapshot);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task A_root_with_less_displacement_than_its_model_resolution_should_refuse_all_three_rounds(bool edgeZone)
    {
        var stock = Stock();
        var input = edgeZone ? stock with { Tolerance = .001, Edges = stock.Edges.SetItem(9, stock.Edges[9] with { Tolerance = .02 }) }
            : stock with { Tolerance = .02 };
        var source = ReadStrict(input);
        var snapshot = JsonSerializer.Serialize(input);
        BrepEdgeId[] edges = [new(5), new(9), new(8)];
        await Assert.That(ExactRoundBuilder.TryInsertOpenRounds(source, edges, 2, out var core, out var faces)).IsFalse();
        await Assert.That(core).IsNull();
        await Assert.That(faces.Count).IsEqualTo(0);
        await Assert.That(BrepOperations.TryRoundSelectedEdgesWithRefusal(input, edges.Select(e => new BrepEdgeRound(e, 2)).ToArray(),
            out var portable, out var added, out var refusal)).IsFalse();
        await Assert.That(portable).IsNull();
        await Assert.That(added.IsEmpty).IsTrue();
        if (refusal is not BrepSelectedRoundRefusal.RoundTooSmall small)
            throw new InvalidOperationException("The root edge needs a resolvable section.");
        await Assert.That(small.Details.Edge.Index).IsEqualTo(9);
        await Assert.That(small.Details.Tolerance).IsEqualTo(.02);
        await Assert.That(Math.Abs(small.Details.TurnRadians - 0.261799384931956)).IsLessThan(1e-10);
        await Assert.That(Math.Abs(small.Details.SmallestRadius - 2.31777631331697)).IsLessThan(1e-9);
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(snapshot);
    }

    private static BrepRecord Stock() => BrepOperations.Boolean(BrepConverter.ToRecordWithRadialUses(MakeFrustum()),
        BrepConverter.ToRecordWithRadialUses(MakeRib()), BrepBooleanOperation.Union)
        ?? throw new InvalidOperationException("The original 12-degree cone rib union must be available.");

    private static BrepEdgeId Pick(Brep body, Point3d point) => body.ClosestEdgeTo(point)?.Edge ??
        throw new InvalidOperationException("The native guide witness did not reach an edge.");
}
