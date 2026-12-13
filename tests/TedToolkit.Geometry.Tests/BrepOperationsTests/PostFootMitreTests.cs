// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays blend.rs::post_foot_blends_keep_the_mitre_without_a_through_cut through the ordinary managed entry.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class PostFootMitreTests
{
    [Test]
    [Arguments(true, false)]
    [Arguments(true, true)]
    [Arguments(false, false)]
    [Arguments(false, true)]
    public async Task Should_publish_the_native_mitre_and_keep_the_original_held_post_edge(bool round, bool reverse)
    {
        var input = CreateStock();
        var source = ReadStrict(input);
        await CheckSolid(source);
        await Assert.That(source.GetVolume(1e-9)).IsEqualTo(13000d).Within(3e-9);
        var snapshot = JsonSerializer.Serialize(input);
        var picked = Select(source, reverse);
        var accepted = Apply(input, picked, round);
        await Assert.That(accepted.Succeeded).IsTrue();
        await Assert.That(accepted.Faces.SequenceEqual([new BrepFaceId(9), new BrepFaceId(10)])).IsTrue();
        await Assert.That(accepted.Refusal).IsNull();
        var exchange = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(accepted.Record)) ??
            throw new InvalidOperationException("The original mitre must survive strict exchange.");
        var result = ReadStrict(exchange);
        await CheckSolid(result);
        await Assert.That(result.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((result.Faces.Length, result.Edges.Length, result.Vertices.Length, result.Loops.Length)).IsEqualTo((11, 26, 17, 11));
        var expected = round ? 13000 + 20 * (1 - Math.PI / 4) + (5d / 3 - Math.PI / 2) : 13000 + 10 + 1d / 3;
        await Assert.That(result.GetVolume(1e-9)).IsEqualTo(expected).Within(3e-6);
        await Assert.That(accepted.Faces.All(id => round ? result.GetFace(id).SurfaceLabel is CylinderFaceLabel { Radius: 1 } :
            result.GetFace(id).Plane is not null)).IsTrue();

        var seam = result.GetFaceEdgeIds(accepted.Faces[0]).Intersect(result.GetFaceEdgeIds(accepted.Faces[1])).Single();
        var joint = result.GetEdge(seam);
        await Assert.That(joint.Curve.Evaluate(joint.Interval.Min)).IsEqualTo(new Point3d(11, 11, 4));
        await Assert.That(joint.Curve.Evaluate(joint.Interval.Max)).IsEqualTo(new Point3d(10, 10, 5));
        await Assert.That(joint.Curve is BSplineCurve curve && curve.Degree == (round ? 2 : 1)).IsTrue();
        await Assert.That(result.TryBoundEdgeTrimGap(seam, 5e-7, out _)).IsTrue();

        var upper = Pick(source, new(10, 10, 10));
        var original = source.GetEdge(upper);
        var kept = result.GetEdge(upper);
        await Assert.That(kept.Curve.Evaluate(kept.Interval.Min).OffsetFrom(new(10, 10, 5)).Length).IsLessThan(1e-12);
        await Assert.That(kept.Interval.Min).IsGreaterThan(original.Interval.Min);
        await Assert.That(kept.Interval.Max).IsEqualTo(original.Interval.Max);
        var oldUpper = input.Edges[upper.Index];
        var newUpper = exchange.Edges[upper.Index];
        await Assert.That(JsonSerializer.Serialize(newUpper.Curve)).IsEqualTo(JsonSerializer.Serialize(oldUpper.Curve));
        await Assert.That(newUpper.MassAttribute).IsEqualTo(oldUpper.MassAttribute);
        var beforeUses = oldUpper.Uses ?? throw new InvalidOperationException("Expected both original wall trims.");
        var afterUses = newUpper.Uses ?? throw new InvalidOperationException("Expected both retained wall trims.");
        await Assert.That(afterUses.Select(use => (use.Face, use.IsUpper)).SequenceEqual(beforeUses.Select(use => (use.Face, use.IsUpper))))
            .IsTrue();
        await Assert.That(result.TryBoundEdgeTrimGap(upper, 5e-7, out _)).IsTrue();
        for (var i = 0; i < beforeUses.Length; i++)
        {
            var before = TrimAt(input, beforeUses[i]);
            var after = TrimAt(exchange, afterUses[i]);
            await Assert.That(JsonSerializer.Serialize(after.ParameterCurve)).IsEqualTo(JsonSerializer.Serialize(before.ParameterCurve));
            await Assert.That(after.ParameterInterval).IsEqualTo((TrimIntervalRecord?)new TrimIntervalRecord(kept.Interval.Min, kept.Interval.Max));
        }
        for (var i = 0; i < source.Faces.Length; i++)
        {
            var id = new BrepFaceId(i);
            var own = source.GetFace(id).Plane ?? throw new InvalidOperationException("Expected original planar owners.");
            var keptSurface = result.GetFace(id).Plane ?? throw new InvalidOperationException("Expected the retained affine chart.");
            await Assert.That((keptSurface.Origin, keptSurface.AxisU, keptSurface.AxisV)).IsEqualTo((own.Origin, own.AxisU, own.AxisV));
            await Assert.That(result.GetFace(id).ModeledDomain).IsEqualTo(source.GetFace(id).ModeledDomain);
        }
        var material = result.ClassifyPoint(new(10.25, 10.25, 4.25));
        var outside = result.ClassifyPoint(new(10.8, 10.8, 4.25));
        await Assert.That(material.Region is { } inside && !result.GetRegion(inside).IsVoid).IsTrue();
        await Assert.That(outside.Region is { } exterior && result.GetRegion(exterior).IsExterior).IsTrue();
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(snapshot);
    }

    [Test]
    [Arguments(true)]
    [Arguments(false)]
    public async Task Should_refuse_a_boss_inside_the_mitre_sweep_before_publishing_either_arm(bool round)
    {
        var input = CreateStock(blocked: true);
        var stock = ReadStrict(input);
        await CheckSolid(stock);
        var material = stock.ClassifyPoint(new(10.45, 10.45, 4.1));
        await Assert.That(material.Region is { } inside && !stock.GetRegion(inside).IsVoid).IsTrue();
        var snapshot = JsonSerializer.Serialize(input);
        foreach (var reverse in new[] { false, true })
        {
            var guides = Select(stock, reverse);
            var kind = round ? BrepBlendRunOutKind.Round : BrepBlendRunOutKind.Chamfer;
            await Assert.That(stock.TryPreparePostFootMitre(new(guides[0], 1), new(guides[1], 1), kind, 5e-7, default, out _)).IsTrue();
            var result = Apply(input, guides, round);
            await Assert.That(result.Succeeded).IsFalse();
            await Assert.That(result.Record).IsNull();
            await Assert.That(result.Faces.Length).IsEqualTo(0);
            await Assert.That(result.Refusal).IsNull();
            await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(snapshot);
        }
    }

    private static (bool Succeeded, BrepRecord? Record, BrepFaceId[] Faces, object? Refusal) Apply(BrepRecord input, BrepEdgeId[] picks, bool round)
    {
        if (round)
        {
            var selected = picks.Select(id => new BrepEdgeRound(id, 1)).ToArray();
            var succeeded = BrepOperations.TryRoundSelectedEdgesWithRefusal(input, selected, out var record, out var ids, out var refusal);
            return (succeeded, record, ids.ToArray(), refusal);
        }
        var success = BrepOperations.TryBlendRunOutWithRefusal(input, picks, BrepBlendRunOutKind.Chamfer, [1d, 1d],
            out var body, out var made, out var failure);
        return (success, body, made.ToArray(), failure);
    }

    private static BrepRecord CreateStock(bool blocked = false)
    {
        static Brep Box(Vector3d point, double x, double y, double z) =>
            BrepPrimitives.CreateBox(Frame3d.Identity.Translate(point), x, y, z);
        var joined = Brep.Boolean(Box(default, 50, 50, 4), Box(new(0, 0, 4), 10, 10, 30), BrepBooleanOperation.Union);
        if (blocked)
            joined = Brep.Boolean(joined, Box(new(10.35, 10.35, 4), .25, .25, 1), BrepBooleanOperation.Union);
        var record = BrepConverter.ToRecordWithRadialUses(joined);
        var upper = Pick(joined, new(10, 10, 10)).Index;
        return record with { Edges = record.Edges.SetItem(upper, record.Edges[upper] with { MassAttribute = new(2, .5) }) };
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

    private static TrimRecord TrimAt(BrepRecord body, EdgeUseReferenceRecord use) =>
        body.Loops[body.Faces[use.Face].Loops[use.LoopIndex]].Trims[use.TrimIndex];

    private static BrepEdgeId[] Select(Brep body, bool reverse)
    {
        var a = Pick(body, new(10, 5, 4));
        var b = Pick(body, new(5, 10, 4));
        return reverse ? [b, a] : [a, b];
    }

    private static BrepEdgeId Pick(Brep body, Point3d point) => body.ClosestEdgeTo(point)?.Edge ??
        throw new InvalidOperationException("Expected the original guide or held upright.");
}
