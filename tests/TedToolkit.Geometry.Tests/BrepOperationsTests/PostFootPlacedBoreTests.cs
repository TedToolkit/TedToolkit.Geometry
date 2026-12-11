// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the round in post_foot_blends_clear_a_distant_cylindrical_bore_after_rotation.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class PostFootPlacedBoreTests
{
    private const double Radius = 4.2;
    private const double Tolerance = 5e-7;

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_round_the_rotated_post_foot_and_keep_the_distant_through_bore(bool bored)
    {
        var (input, body, rotation) = ReadStock(bored ? new(34, 30, -1) : null, 1.5);
        var snapshot = JsonSerializer.Serialize(input);
        var selection = Select(body, rotation);
        await CheckSolid(body);
        await Assert.That(IsMaterial(body, rotation.Transform(new Point3d(34, 30, 2)))).IsEqualTo(!bored);
        await Assert.That(BrepOperations.TryRoundSelectedEdgesWithRefusal(input, selection, out var published, out var added,
            out var refusal)).IsTrue();
        await Assert.That(refusal).IsNull();
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(snapshot);
        if (published is null)
            throw new InvalidOperationException("The original stock must build the two placed rounds.");
        var roundTrip = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(published)) ??
            throw new InvalidOperationException("The placed round must round-trip on the original bore charts.");
        BrepConverter.ValidateRecord(roundTrip);
        roundTrip.ValidateTopology(requireMatchingTrimParameters: true);
        var rounded = BrepConverter.ToKernel(roundTrip, validateTopology: true);
        await CheckSolid(rounded);
        await Assert.That(added.SequenceEqual([new BrepFaceId(body.Faces.Length), new BrepFaceId(body.Faces.Length + 1)])).IsTrue();
        await Assert.That(added.All(id => rounded.GetFace(id).SurfaceLabel is CylinderFaceLabel { Radius: Radius })).IsTrue();
        await Assert.That((rounded.Faces.Length, rounded.Edges.Length, rounded.Vertices.Length, rounded.Loops.Length))
            .IsEqualTo(bored ? (16, 43, 28, 19) : (15, 40, 26, 16));

        var expected = 12900 - (bored ? 9 * Math.PI : 0) + 20 * (1 - Math.PI / 4) * Radius * Radius;
        await Assert.That(Math.Abs(rounded.GetVolume(1e-9) / expected - 1)).IsLessThan(1e-9);
        var offset = Radius / 8;
        foreach (var (point, inside) in new (Point3d, bool)[]
        {
            (new(34, 30, 2), !bored), (new(37, 30, 2), true),
            (new(10 + offset, 5, 4 + offset), true), (new(5, 10 + offset, 4 + offset), true),
        })
            await Assert.That(IsMaterial(rounded, rotation.Transform(point))).IsEqualTo(inside);
        if (bored)
            await CheckHeldBore(input, body, roundTrip, rounded);
    }

    [Test]
    public async Task Should_refuse_the_through_bore_in_the_actual_placed_sweep_without_edits()
    {
        var (clear, clearBody, rotation) = ReadStock(null, .5);
        var point = rotation.Transform(new Point3d(10.8, 5, 4.2));
        await Assert.That(IsMaterial(clearBody, point)).IsFalse();
        await Assert.That(BrepOperations.TryRoundSelectedEdgesWithRefusal(clear, Select(clearBody, rotation), out var witness,
            out _, out _)).IsTrue();
        if (witness is null)
            throw new InvalidOperationException("The unbored operation must place material in the requested cylinder.");
        await Assert.That(IsMaterial(BrepConverter.ToKernel(witness, validateTopology: true), point)).IsTrue();

        var (input, body, _) = ReadStock(new(10.8, 5, -1), .5);
        var snapshot = JsonSerializer.Serialize(input);
        var selection = Select(body, rotation);
        await CheckSolid(body);
        await Assert.That(IsMaterial(body, rotation.Transform(new Point3d(10.8, 5, 2)))).IsFalse();
        await Assert.That(body.TryPreparePostFootSeparateEnds(selection[0], selection[1], Tolerance, default, out var geometry)).IsTrue();
        if (geometry is null)
            throw new InvalidOperationException("The crossing bore must leave the two ordinary guides intact.");
        await Assert.That(body.TryCertifyPostFootPlacedEndCorridor(geometry, Tolerance, default, out _)).IsFalse();
        await Assert.That(BrepOperations.TryRoundSelectedEdgesWithRefusal(input, selection, out var failed, out var added,
            out _)).IsFalse();
        await Assert.That(failed).IsNull();
        await Assert.That(added.IsEmpty).IsTrue();
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(snapshot);
    }

    private static async Task CheckHeldBore(BrepRecord before, Brep source, BrepRecord after, Brep rounded)
    {
        var faceId = Enumerable.Range(0, source.Faces.Length).Select(i => new BrepFaceId(i))
            .Single(id => source.GetFace(id).SurfaceLabel is CylinderFaceLabel { Radius: 1.5 });
        var original = source.GetFace(faceId);
        var boreWall = rounded.GetFace(faceId);
        await Assert.That(boreWall.SurfaceLabel).IsEqualTo(original.SurfaceLabel);
        await Assert.That(JsonSerializer.Serialize(after.Faces[faceId.Index])).IsEqualTo(JsonSerializer.Serialize(before.Faces[faceId.Index]));
        await Assert.That(JsonSerializer.Serialize(after.Loops[after.Faces[faceId.Index].Loops.Single()]))
            .IsEqualTo(JsonSerializer.Serialize(before.Loops[before.Faces[faceId.Index].Loops.Single()]));
        var rims = source.GetFaceEdgeIds(faceId);
        await Assert.That(rims.Length).IsEqualTo(3);
        foreach (var id in rims)
        {
            var oldEdge = before.Edges[id.Index];
            var keptEdge = after.Edges[id.Index];
            await Assert.That(JsonSerializer.Serialize(keptEdge)).IsEqualTo(JsonSerializer.Serialize(oldEdge));
            await Assert.That(rounded.TryBoundEdgeTrimGap(id, Tolerance, out var gap) && gap <= Tolerance).IsTrue();
            foreach (var use in oldEdge.Uses ?? throw new InvalidOperationException("The original bore must have authored radial uses."))
            {
                var oldLoop = before.Faces[use.Face].Loops[use.LoopIndex];
                var keptLoop = after.Faces[use.Face].Loops[use.LoopIndex];
                await Assert.That(keptLoop).IsEqualTo(oldLoop);
                await Assert.That(JsonSerializer.Serialize(after.Loops[keptLoop].Trims[use.TrimIndex]))
                    .IsEqualTo(JsonSerializer.Serialize(before.Loops[oldLoop].Trims[use.TrimIndex]));
            }
        }
    }

    private static async Task CheckSolid(Brep body)
    {
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));
    }

    private static (BrepRecord Record, Brep Body, Transform3d Rotation) ReadStock(Vector3d? boreOrigin, double boreRadius)
    {
        var post = Brep.Boolean(Box(default, 50, 50, 4), Box(new(0, 0, 4), 10, 10, 30), BrepBooleanOperation.Union);
        var raw = Brep.Boolean(post, Box(new(10, 10, -1), 5, 5, 6), BrepBooleanOperation.Difference);
        if (boreOrigin is { } origin)
        {
            var drill = BrepPrimitives.CreateCylinder(Frame3d.Identity.Translate(origin), boreRadius, 6);
            raw = Brep.Boolean(raw, drill, BrepBooleanOperation.Difference);
        }
        var rotation = Transform3d.CreateAxisRotation(default, new(0, 0, 1), Math.PI / 6);
        var record = BrepConverter.ToRecordWithRadialUses(raw.Transform(rotation));
        record.ValidateTopology(requireMatchingTrimParameters: true);
        return (record, BrepConverter.ToKernel(record, validateTopology: true), rotation);

        static Brep Box(Vector3d origin, double x, double y, double z) => BrepPrimitives.CreateBox(Frame3d.Identity.Translate(origin), x, y, z);
    }

    private static BrepEdgeRound[] Select(Brep body, Transform3d rotation)
    {
        return [new(Pick(new(10, 5, 4)), Radius), new(Pick(new(5, 10, 4)), Radius)];

        BrepEdgeId Pick(Point3d point) => body.ClosestEdgeTo(rotation.Transform(point))?.Edge ??
            throw new InvalidOperationException("The original placed guide must remain selectable.");
    }

    private static bool IsMaterial(Brep body, Point3d point) => body.ClassifyPoint(point, includeBoundary: false).Region is { } id
        ? !body.GetRegion(id).IsVoid : throw new InvalidOperationException("The native test point must classify away from the boundary.");
}
