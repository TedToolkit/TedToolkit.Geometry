// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays blend.rs::post_foot_blends_stop_at_two_independent_cutout_corners_in_one_call.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class PostFootIndependentPairTests
{
    [Test]
    [Arguments(true, 2d)]
    [Arguments(false, 5d)]
    public async Task Should_publish_the_two_native_pairs_in_the_same_order_after_selection_reversal(bool round, double size)
    {
        var input = CreateStock();
        var original = ReadStrict(input);
        await CheckBody(original);
        await Assert.That((original.Faces.Length, original.Edges.Length, original.Vertices.Length, original.Loops.Length))
            .IsEqualTo((20, 56, 36, 22));
        await Assert.That(original.GetVolume(1e-9)).IsEqualTo(15800d).Within(3e-9);
        var snapshot = JsonSerializer.Serialize(input);
        var (left, right) = PickPairs(original);
        BrepEdgeId[] nativeOrder = [left[0], right[0], left[1], right[1]];
        var expectedFaces = new[] { new BrepFaceId(20), new BrepFaceId(21), new BrepFaceId(22), new BrepFaceId(23) };

        var first = Apply(input, nativeOrder, round, size);
        var reverse = Apply(input, nativeOrder.Reverse().ToArray(), round, size);
        await Assert.That(first.Accepted && reverse.Accepted).IsTrue();
        await Assert.That(first.Refusal).IsNull();
        await Assert.That(reverse.Refusal).IsNull();
        await Assert.That(first.Faces.SequenceEqual(expectedFaces)).IsTrue();
        await Assert.That(reverse.Faces.SequenceEqual(expectedFaces)).IsTrue();
        await Assert.That(JsonSerializer.Serialize(first.Record)).IsEqualTo(JsonSerializer.Serialize(reverse.Record));
        var exchanged = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(first.Record)) ??
            throw new InvalidOperationException("Both pairs must survive strict exchange in one body.");
        var body = ReadStrict(exchanged);
        await CheckBody(body);
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length, body.Loops.Length))
            .IsEqualTo(round ? (24, 68, 44, 26) : (24, 64, 40, 26));
        var section = round ? 1 - Math.PI / 4 : .5;
        await Assert.That(body.GetVolume(1e-9)).IsEqualTo(15800 + 40 * section * size * size).Within(3e-6);
        foreach (var faceId in expectedFaces)
        {
            var face = body.GetFace(faceId);
            await Assert.That(round ? face.SurfaceLabel is CylinderFaceLabel { Radius: 2 } : face.Plane is not null).IsTrue();
            var boundary = body.GetFaceEdgeIds(faceId);
            await Assert.That(boundary.Length).IsEqualTo(4);
            foreach (var edge in boundary)
                await Assert.That(body.TryBoundEdgeTrimGap(edge, 5e-7, out _)).IsTrue();
        }
        foreach (var x in new[] { 10d, 40d })
            await Assert.That(body.Vertices.ToArray().Any(vertex => vertex.Point == new Point3d(x, 10, 4 + size))).IsTrue();
        foreach (var x in new[] { 10.25, 39.75 })
        {
            var aperture = body.ClassifyPoint(new(x, 10.25, 4.25));
            await Assert.That(aperture.Region is { } id && body.GetRegion(id).IsExterior).IsTrue();
        }
        var bridge = body.ClassifyPoint(new(25, 25, 2));
        await Assert.That(bridge.Region is { } material && !body.GetRegion(material).IsVoid).IsTrue();
        var underside = Enumerable.Range(0, original.Faces.Length).Single(i =>
            original.GetFace(new BrepFaceId(i)).Plane is { } plane && plane.Origin.Z == 0 && Math.Abs(plane.Normal.Z) == 1);
        await Assert.That(input.Faces[underside].Loops.Length).IsEqualTo(3);
        await Assert.That(JsonSerializer.Serialize(exchanged.Faces[underside])).IsEqualTo(JsonSerializer.Serialize(input.Faces[underside]));
        foreach (var loop in input.Faces[underside].Loops)
            await Assert.That(JsonSerializer.Serialize(exchanged.Loops[loop])).IsEqualTo(JsonSerializer.Serialize(input.Loops[loop]));
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(snapshot);
    }

    [Test]
    [Arguments(true, 2d)]
    [Arguments(false, 5d)]
    public async Task Should_discard_a_complete_first_pair_if_the_other_pair_cannot_reuse_its_retired_guide(bool round, double size)
    {
        var input = CreateStock();
        var (left, right) = PickPairs(ReadStrict(input));
        int firstCorner = SharedCorner(input, left);
        int secondCorner = SharedCorner(input, right);
        var retired = (firstCorner < secondCorner ? right : left)[0];
        var available = firstCorner < secondCorner ? left : right;
        input = input with { Edges = input.Edges.SetItem(retired.Index, input.Edges[retired.Index] with { MassAttribute = new(2, .5) }) };
        var snapshot = JsonSerializer.Serialize(input);
        await CheckBody(ReadStrict(input));
        await Assert.That(Apply(input, available, round, size).Accepted).IsTrue();
        BrepEdgeId[] selection = [left[0], right[0], left[1], right[1]];
        foreach (var picks in new[] { selection, selection.Reverse().ToArray() })
        {
            var refused = Apply(input, picks, round, size);
            await Assert.That(refused.Accepted).IsFalse();
            await Assert.That(refused.Record).IsNull();
            await Assert.That(refused.Faces.Length).IsEqualTo(0);
            await Assert.That(refused.Refusal).IsNull();
            await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(snapshot);
        }
    }

    private static (bool Accepted, BrepRecord? Record, BrepFaceId[] Faces, object? Refusal) Apply(BrepRecord source,
        BrepEdgeId[] picks, bool round, double size)
    {
        if (round)
        {
            var requests = picks.Select(id => new BrepEdgeRound(id, size)).ToArray();
            var accepted = BrepOperations.TryRoundSelectedEdgesWithRefusal(source, requests, out var result, out var faces, out var refusal);
            return (accepted, result, faces.ToArray(), refusal);
        }
        var distances = picks.Select(_ => size).ToArray();
        var chamfered = BrepOperations.TryBlendRunOutWithRefusal(source, picks, BrepBlendRunOutKind.Chamfer, distances,
            out var body, out var made, out var failure);
        return (chamfered, body, made.ToArray(), failure);
    }

    private static BrepRecord CreateStock()
    {
        static Brep Box(Vector3d origin, double x, double y, double z) =>
            BrepPrimitives.CreateBox(Frame3d.Identity.Translate(origin), x, y, z);
        var post = Brep.Boolean(Box(default, 50, 50, 4), Box(new(0, 0, 4), 10, 10, 30), BrepBooleanOperation.Union);
        var opening = Brep.Boolean(post, Box(new(10, 10, -1), 5, 5, 6), BrepBooleanOperation.Difference);
        var second = Brep.Boolean(opening, Box(new(40, 0, 4), 10, 10, 30), BrepBooleanOperation.Union);
        var stock = Brep.Boolean(second, Box(new(35, 10, -1), 5, 5, 6), BrepBooleanOperation.Difference);
        return BrepConverter.ToRecordWithRadialUses(stock);
    }

    private static Brep ReadStrict(BrepRecord record)
    {
        BrepConverter.ValidateRecord(record);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        return BrepConverter.ToKernel(record, validateTopology: true);
    }

    private static async Task CheckBody(Brep body)
    {
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();
    }

    private static (BrepEdgeId[] Left, BrepEdgeId[] Right) PickPairs(Brep body) =>
        ([Pick(body, new(10, 5, 4)), Pick(body, new(5, 10, 4))], [Pick(body, new(40, 5, 4)), Pick(body, new(45, 10, 4))]);

    private static int SharedCorner(BrepRecord body, BrepEdgeId[] pair)
    {
        var a = body.Edges[pair[0].Index];
        var b = body.Edges[pair[1].Index];
        return new[] { a.StartVertex, a.EndVertex }.Intersect([b.StartVertex, b.EndVertex]).Single() ??
            throw new InvalidOperationException("Expected one shared original vertex per pair.");
    }

    private static BrepEdgeId Pick(Brep body, Point3d point) => body.ClosestEdgeTo(point)?.Edge ??
        throw new InvalidOperationException("The selected native guide must exist in the original stock.");
}
