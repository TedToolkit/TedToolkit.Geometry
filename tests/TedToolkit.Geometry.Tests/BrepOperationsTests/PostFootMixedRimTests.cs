// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the shorter independent pair from blend.rs::post_foot_blends_report_the_shortest_support_across_independent_pairs.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class PostFootMixedRimTests
{
    [Test]
    [Arguments(true, false)]
    [Arguments(true, true)]
    [Arguments(false, false)]
    [Arguments(false, true)]
    public async Task Should_report_the_shorter_original_rim_and_keep_the_longer_rim_when_retried(bool round, bool reverse)
    {
        var input = CreateStock();
        var stock = ReadStrict(input);
        await CheckSolid(stock);
        await Assert.That((stock.Faces.Length, stock.Edges.Length, stock.Vertices.Length, stock.Loops.Length)).IsEqualTo((20, 56, 36, 22));
        await Assert.That(stock.GetVolume(1e-9)).IsEqualTo(15840d).Within(3e-9);
        var chosen = Select(stock, reverse);
        var snapshot = JsonSerializer.Serialize(input);
        var refusal = Apply(input, chosen, round, 6);
        await Assert.That(refusal.Accepted).IsFalse();
        await Assert.That(refusal.Record).IsNull();
        await Assert.That(refusal.Faces.Length).IsEqualTo(0);
        var fit = refusal.Fit ?? throw new InvalidOperationException("Expected the shorter original support's exact fit.");
        await Assert.That(fit).IsEqualTo((Pick(stock, new(40, 5, 4)), new Coordinate3(40, 5, 4), 3d));
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(snapshot);

        var attempt = Apply(input, chosen, round, fit.Limit);
        await Assert.That(attempt.Accepted).IsTrue();
        await Assert.That(attempt.Fit).IsNull();
        await Assert.That(attempt.Faces.SequenceEqual([new BrepFaceId(20), new BrepFaceId(21)])).IsTrue();
        var exchanged = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(attempt.Record)) ??
            throw new InvalidOperationException("The exact retry must survive strict exchange.");
        var body = ReadStrict(exchanged);
        await CheckSolid(body);
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length, body.Loops.Length)).IsEqualTo((22, 61, 39, 24));
        var section = round ? 1 - Math.PI / 4 : .5;
        await Assert.That(body.GetVolume(1e-9)).IsEqualTo(15840 + 180 * section).Within(3e-6);
        await Assert.That(attempt.Faces.All(id => round ? body.GetFace(id).SurfaceLabel is CylinderFaceLabel { Radius: 3 } :
            body.GetFace(id).Plane is not null)).IsTrue();

        var shortSlot = Pick(stock, new(38.5, 10, 4));
        var longSlot = Pick(stock, new(40, 12.5, 4));
        var originalShort = stock.GetEdge(shortSlot);
        var originalLong = stock.GetEdge(longSlot);
        var shortFar = VertexAt(stock, originalShort, new(37, 10, 4));
        var longFar = VertexAt(stock, originalLong, new(40, 15, 4));
        var newShort = body.GetEdge(shortSlot);
        var newLong = body.GetEdge(longSlot);
        await Assert.That(newShort.StartVertex).IsEqualTo((BrepVertexId?)shortFar);
        await Assert.That(body.GetVertex(shortFar).Point).IsEqualTo(new Point3d(37, 10, 4));
        var seamVertex = newShort.EndVertex ?? throw new InvalidOperationException("Expected the shared top section.");
        await Assert.That(body.GetVertex(seamVertex).Point).IsEqualTo(new Point3d(40, 10, 7));
        await Assert.That(body.GetVertex(longFar).Point).IsEqualTo(new Point3d(40, 15, 4));
        await Assert.That(VertexAt(body, newLong, new(40, 15, 4))).IsEqualTo(longFar);
        await Assert.That(VertexAt(body, newLong, new(40, 13, 4))).IsNotEqualTo(longFar);
        await Assert.That(newLong.Interval.Length).IsLessThan(originalLong.Interval.Length);
        await Assert.That(JsonSerializer.Serialize(exchanged.Edges[longSlot.Index].Curve))
            .IsEqualTo(JsonSerializer.Serialize(input.Edges[longSlot.Index].Curve));
        await Assert.That(body.TryBoundEdgeTrimGap(shortSlot, 5e-7, out _)).IsTrue();
        await Assert.That(body.TryBoundEdgeTrimGap(longSlot, 5e-7, out _)).IsTrue();
        var previousUses = input.Edges[longSlot.Index].Uses ?? throw new InvalidOperationException("Expected original authored radial uses.");
        var keptUses = exchanged.Edges[longSlot.Index].Uses ?? throw new InvalidOperationException("Expected both original authored trims.");
        await Assert.That(keptUses.Select(use => (use.Face, use.IsUpper)).SequenceEqual(previousUses.Select(use => (use.Face, use.IsUpper))))
            .IsTrue();
        for (var i = 0; i < previousUses.Length; i++)
        {
            var a = TrimAt(input, previousUses[i]);
            var b = TrimAt(exchanged, keptUses[i]);
            await Assert.That(JsonSerializer.Serialize(b.ParameterCurve)).IsEqualTo(JsonSerializer.Serialize(a.ParameterCurve));
            await Assert.That(b.ParameterInterval).IsEqualTo((TrimIntervalRecord?)new TrimIntervalRecord(newLong.Interval.Min, newLong.Interval.Max));
        }

        var aperture = body.ClassifyPoint(new(39.75, 10.25, 4.25));
        await Assert.That(aperture.Region is { } region && body.GetRegion(region).IsExterior).IsTrue();
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(snapshot);
    }

    [Test]
    [Arguments(true)]
    [Arguments(false)]
    public async Task Should_omit_the_mixed_rim_limit_when_an_original_occupied_sweep_blocks_its_retry(bool round)
    {
        var input = CreateStock(blocked: true);
        var body = ReadStrict(input);
        await CheckSolid(body);
        var source = JsonSerializer.Serialize(input);
        foreach (var reverse in new[] { false, true })
        foreach (var ask in new[] { 6d, 3d })
        {
            var refused = Apply(input, Select(body, reverse), round, ask);
            await Assert.That(refused.Accepted).IsFalse();
            await Assert.That(refused.Record).IsNull();
            await Assert.That(refused.Faces.Length).IsEqualTo(0);
            await Assert.That(refused.Fit).IsNull();
            await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(source);
        }
    }

    private static (bool Accepted, BrepRecord? Record, BrepFaceId[] Faces, (BrepEdgeId Edge, Coordinate3 At, double Limit)? Fit) Apply(
        BrepRecord input, BrepEdgeId[] selected, bool round, double size)
    {
        if (round)
        {
            var requests = selected.Select(id => new BrepEdgeRound(id, size)).ToArray();
            var accepted = BrepOperations.TryRoundSelectedEdgesWithRefusal(input, requests, out var result, out var faces, out var refusal);
            return (accepted, result, faces.ToArray(), refusal is BrepSelectedRoundRefusal.SeparateEndRailLeavesFace radius
                ? (radius.Edge, radius.EdgeMidpoint, radius.FitRadius) : null);
        }
        var success = BrepOperations.TryBlendRunOutWithRefusal(input, selected, BrepBlendRunOutKind.Chamfer, [size, size],
            out var body, out var made, out var failure);
        return (success, body, made.ToArray(), failure is { } distance ? (distance.Edge, distance.EdgeMidpoint, distance.RetrySetback) : null);
    }

    private static BrepRecord CreateStock(bool blocked = false)
    {
        static Brep Box(Vector3d origin, double x, double y, double z) =>
            BrepPrimitives.CreateBox(Frame3d.Identity.Translate(origin), x, y, z);
        var post = Brep.Boolean(Box(default, 50, 50, 4), Box(new(0, 0, 4), 10, 10, 30), BrepBooleanOperation.Union);
        var first = Brep.Boolean(post, Box(new(10, 10, -1), 5, 5, 6), BrepBooleanOperation.Difference);
        var second = Brep.Boolean(first, Box(new(40, 0, 4), 10, 10, 30), BrepBooleanOperation.Union);
        var stock = Brep.Boolean(second, Box(new(37, 10, -1), 3, 5, 6), BrepBooleanOperation.Difference);
        if (blocked)
            stock = Brep.Boolean(stock, Box(new(38.5, 4, 4), 1, 2, 2), BrepBooleanOperation.Union);
        return BrepConverter.ToRecordWithRadialUses(stock);
    }

    private static Brep ReadStrict(BrepRecord record)
    {
        BrepConverter.ValidateRecord(record);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        return BrepConverter.ToKernel(record, validateTopology: true);
    }

    private static async Task CheckSolid(Brep body)
    {
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();
    }

    private static BrepEdgeId[] Select(Brep body, bool reverse)
    {
        var a = Pick(body, new(40, 5, 4));
        var b = Pick(body, new(45, 10, 4));
        return reverse ? [b, a] : [a, b];
    }

    private static TrimRecord TrimAt(BrepRecord body, EdgeUseReferenceRecord use) =>
        body.Loops[body.Faces[use.Face].Loops[use.LoopIndex]].Trims[use.TrimIndex];

    private static BrepVertexId VertexAt(Brep body, BrepEdge edge, Point3d point) =>
        new[] { edge.StartVertex, edge.EndVertex }.OfType<BrepVertexId>().Single(id => body.GetVertex(id).Point == point);

    private static BrepEdgeId Pick(Brep body, Point3d point) => body.ClosestEdgeTo(point)?.Edge ??
        throw new InvalidOperationException("Expected the original opening guide or rim.");
}
