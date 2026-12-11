// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the cardinal equal-distance cases of blend.rs::post_foot_blends_*.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class PostFootCardinalChamferTests
{
    [Test]
    [Arguments(false, false, false)]
    [Arguments(false, false, true)]
    [Arguments(true, false, false)]
    [Arguments(true, false, true)]
    [Arguments(false, true, false)]
    [Arguments(false, true, true)]
    public async Task Should_publish_original_cardinal_facets_and_retry_the_exact_limit(bool rounded, bool distant, bool reverse)
    {
        var (source, input) = ReadStock(rounded, distant ? new Vector3d(20, 20, 4) : null);
        await CheckSolid(source);
        var baseline = distant ? 12904d : 12900d;
        await Assert.That(source.GetVolume(1e-9)).IsEqualTo(baseline).Within(3e-9);
        if (rounded)
            await Assert.That(input.Vertices.Any(vertex => vertex.Point == new Coordinate3(Math.BitDecrement(10d), 0, 4))).IsTrue();
        var snapshot = JsonSerializer.Serialize(input);
        var selection = Select(source, reverse);

        await Assert.That(BrepOperations.TryBlendRunOut(input, selection, BrepBlendRunOutKind.Chamfer, [4.75, 4.75],
            out var interior, out var interiorIds)).IsTrue();
        var interiorBody = ReadPortable(interior);
        await CheckSolid(interiorBody);
        await Assert.That(interiorIds.SequenceEqual([new BrepFaceId(source.Faces.Length), new BrepFaceId(source.Faces.Length + 1)])).IsTrue();
        await Assert.That(interiorIds.All(id => interiorBody.GetFace(id).Plane is not null)).IsTrue();
        await Assert.That(interiorBody.GetVolume(1e-9)).IsEqualTo(baseline + 10 * 4.75 * 4.75).Within(3e-6);
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(snapshot);

        await Assert.That(BrepOperations.TryBlendRunOutWithRefusal(input, selection, BrepBlendRunOutKind.Chamfer, [6d, 6d],
            out var rejected, out var absent, out var refusal)).IsFalse();
        await Assert.That(rejected).IsNull();
        await Assert.That(absent.IsEmpty).IsTrue();
        var limit = refusal ?? throw new InvalidOperationException("Expected the proved common chamfer distance.");
        await Assert.That(limit.RetrySetback).IsEqualTo(5d);
        await Assert.That(limit.Edge).IsEqualTo(Pick(source, new(5, 10, 4)));
        await Assert.That(limit.EdgeMidpoint).IsEqualTo(new Coordinate3(5, 10, 4));
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(snapshot);

        var setback = limit.RetrySetback;
        await Assert.That(BrepOperations.TryBlendRunOut(input, selection, BrepBlendRunOutKind.Chamfer, [setback, setback],
            out var result, out var faces)).IsTrue();
        var body = ReadPortable(result);
        await CheckSolid(body);
        await Assert.That(body.GetVolume(1e-9)).IsEqualTo(baseline + 250d).Within(3e-6);
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length, body.Loops.Length))
            .IsEqualTo(distant ? (20, 50, 32, 22) : (15, 38, 24, 16));
        await Assert.That(faces.SequenceEqual([new BrepFaceId(source.Faces.Length), new BrepFaceId(source.Faces.Length + 1)])).IsTrue();
        if (!source.TryPreparePostFootSeparateEnds(new(selection[0], setback), new(selection[1], setback), 5e-7, default, out var geometry) ||
            !source.TryCertifyPostFootEndCorridor(geometry, 5e-7, default, out var corridor))
            throw new InvalidOperationException("Expected both bounded original cap charts for the published facets.");
        var arms = new[] { (geometry.First, corridor.First), (geometry.Second, corridor.Second) };
        for (var i = 0; i < arms.Length; i++)
        {
            var (end, far) = arms[i];
            await Assert.That(body.GetFace(faces[i]) is { Plane: not null, SurfaceLabel: null }).IsTrue();
            await Assert.That(body.GetFaceEdgeIds(faces[i]).Count()).IsEqualTo(4);
            var retained = end.ConsumedRimEnd ?? throw new InvalidOperationException("The exact limit consumes the source rim.");
            await Assert.That(body.GetEdge(end.OpeningRim).StartVertex is { } start && start == retained).IsTrue();
            await Assert.That(body.GetVertex(retained).Point).IsEqualTo(source.GetVertex(retained).Point);
            foreach (var owner in new[] { end.OpeningWall, far.Face })
            {
                var original = source.GetFace(owner).Plane ?? throw new InvalidOperationException("Expected an original cap plane.");
                var kept = body.GetFace(owner).Plane ?? throw new InvalidOperationException("Expected the retained cap plane.");
                await Assert.That((kept.Origin, kept.AxisU, kept.AxisV)).IsEqualTo((original.Origin, original.AxisU, original.AxisV));
                var rib = body.GetFaceEdgeIds(faces[i]).Intersect(body.GetFaceEdgeIds(owner)).Single();
                await Assert.That(body.GetEdge(rib).Curve is BSplineCurve { Degree: 1, ControlPoints.Length: 2 }).IsTrue();
                await Assert.That(body.TryBoundEdgeTrimGap(rib, 5e-7, out _)).IsTrue();
            }
        }
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(snapshot);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_refuse_the_near_boss_and_omit_an_unbuildable_setback(bool reverse)
    {
        var (source, input) = ReadStock(rounded: false, new(10.5, 4, 4));
        await CheckSolid(source);
        await Assert.That(source.GetVolume(1e-9)).IsEqualTo(12904d).Within(3e-9);
        var snapshot = JsonSerializer.Serialize(input);
        var selected = Select(source, reverse);
        foreach (var setback in new[] { 4.75, 5d, 6d })
        {
            await Assert.That(BrepOperations.TryBlendRunOutWithRefusal(input, selected, BrepBlendRunOutKind.Chamfer, [setback, setback],
                out var rejected, out var absent, out var refusal)).IsFalse();
            await Assert.That(rejected).IsNull();
            await Assert.That(absent.IsEmpty).IsTrue();
            await Assert.That(refusal).IsNull();
            await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(snapshot);
        }
    }

    private static (Brep Source, BrepRecord Record) ReadStock(bool rounded, Vector3d? boss)
    {
        static Brep Box(Vector3d origin, double x, double y, double z) =>
            BrepPrimitives.CreateBox(Frame3d.Identity.Translate(origin), x, y, z);
        var post = Brep.Boolean(Box(default, 50, 50, 4), Box(new(0, 0, 4), 10, 10, 30), BrepBooleanOperation.Union);
        var stock = Brep.Boolean(post, Box(new(10, 10, -1), 5, 5, 6), BrepBooleanOperation.Difference);
        if (boss is { } origin)
            stock = Brep.Boolean(stock, Box(origin, 1, 2, 2), BrepBooleanOperation.Union);
        var record = BrepConverter.ToRecordWithRadialUses(stock);
        if (rounded)
        {
            var vertex = Enumerable.Range(0, record.Vertices.Length).Single(i => record.Vertices[i].Point == new Coordinate3(10, 0, 4));
            var original = record.Vertices[vertex];
            var moved = original with { Point = original.Point with { X = Math.BitDecrement(original.Point.X) } };
            record = record with { Vertices = record.Vertices.SetItem(vertex, moved) };
        }
        return (ReadStrict(record), record);
    }

    private static Brep ReadPortable(BrepRecord? record) =>
        ReadStrict(JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(record)) ??
            throw new InvalidOperationException("The two chamfer faces must survive strict portable exchange."));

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
        var first = Pick(body, new(10, 5, 4));
        var second = Pick(body, new(5, 10, 4));
        return reverse ? [second, first] : [first, second];
    }

    private static BrepEdgeId Pick(Brep body, Point3d point) => body.ClosestEdgeTo(point)?.Edge ??
        throw new InvalidOperationException("Expected a guide in the original bounded topology.");
}
