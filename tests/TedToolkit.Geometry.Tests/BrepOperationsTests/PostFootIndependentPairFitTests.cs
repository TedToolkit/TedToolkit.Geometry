// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays blend.rs::post_foot_blends_report_the_shortest_support_across_independent_pairs.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class PostFootIndependentPairFitTests
{
    [Test]
    [Arguments(true, 6d)]
    [Arguments(false, 6d)]
    [Arguments(true, 4d)]
    [Arguments(false, 4d)]
    public async Task Should_report_the_shortest_original_support_and_replay_the_same_four_picks(bool round, double asked)
    {
        var input = CreateStock();
        var source = ReadStrict(input);
        await CheckSolid(source);
        await Assert.That((source.Faces.Length, source.Edges.Length, source.Vertices.Length, source.Loops.Length)).IsEqualTo((20, 56, 36, 22));
        await Assert.That(source.GetVolume(1e-9)).IsEqualTo(15840d).Within(3e-9);
        var snapshot = JsonSerializer.Serialize(input);
        var nativePicks = Select(source);
        var limiting = Pick(source, new(40, 5, 4));
        string? published = null;
        foreach (var picks in new[] { nativePicks, nativePicks.Reverse().ToArray() })
        {
            var declined = Apply(input, picks, round, asked);
            await Assert.That(declined.Accepted).IsFalse();
            await Assert.That(declined.Record).IsNull();
            await Assert.That(declined.Faces.Length).IsEqualTo(0);
            var fit = declined.Fit ?? throw new InvalidOperationException("Expected a common retry from the original right opening.");
            await Assert.That(fit).IsEqualTo((limiting, new Coordinate3(40, 5, 4), 3d));
            await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(snapshot);

            var retried = Apply(input, picks, round, fit.Limit);
            await Assert.That(retried.Accepted).IsTrue();
            await Assert.That(retried.Fit).IsNull();
            await Assert.That(retried.Faces.SequenceEqual([new BrepFaceId(20), new BrepFaceId(21), new BrepFaceId(22), new BrepFaceId(23)]))
                .IsTrue();
            var json = JsonSerializer.Serialize(retried.Record);
            if (published is not null)
                await Assert.That(json).IsEqualTo(published);
            published = json;
            var body = ReadStrict(JsonSerializer.Deserialize<BrepRecord>(json) ??
                throw new InvalidOperationException("The accepted common retry must survive strict exchange."));
            await CheckSolid(body);
            await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));
            await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length, body.Loops.Length)).IsEqualTo((24, 67, 43, 26));
            var area = round ? 9 * (1 - Math.PI / 4) : 4.5;
            await Assert.That(body.GetVolume(1e-9)).IsEqualTo(15840 + 40 * area).Within(3e-6);
            foreach (var x in new[] { 10d, 40d })
                await Assert.That(body.Vertices.ToArray().Any(vertex => vertex.Point == new Point3d(x, 10, 7))).IsTrue();
            foreach (var x in new[] { 10.25, 39.75 })
            {
                var aperture = body.ClassifyPoint(new(x, 10.25, 4.25));
                await Assert.That(aperture.Region is { } id && body.GetRegion(id).IsExterior).IsTrue();
            }
            await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(snapshot);
        }
    }

    [Test]
    [Arguments(true)]
    [Arguments(false)]
    public async Task Should_omit_the_common_limit_when_only_the_other_pair_is_obstructed(bool round)
    {
        var input = CreateStock(blockLeft: true);
        var source = ReadStrict(input);
        await CheckSolid(source);
        await Assert.That(source.GetVolume(1e-9)).IsEqualTo(15844d).Within(3e-9);
        var snapshot = JsonSerializer.Serialize(input);
        var all = Select(source);
        var right = new[] { all[1], all[3] };
        var rightOnly = Apply(input, right, round, 6);
        var rightFit = rightOnly.Fit ?? throw new InvalidOperationException("The remote boss must leave the smaller pair's fit available.");
        await Assert.That(rightFit).IsEqualTo((right[0], new Coordinate3(40, 5, 4), 3d));
        await Assert.That(Apply(input, right, round, 3).Accepted).IsTrue();
        foreach (var picks in new[] { all, all.Reverse().ToArray() })
        foreach (var size in new[] { 6d, 4d, 3d })
        {
            var refused = Apply(input, picks, round, size);
            await Assert.That(refused.Accepted).IsFalse();
            await Assert.That(refused.Record).IsNull();
            await Assert.That(refused.Faces.Length).IsEqualTo(0);
            await Assert.That(refused.Fit).IsNull();
            await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(snapshot);
        }
    }

    private static (bool Accepted, BrepRecord? Record, BrepFaceId[] Faces, (BrepEdgeId Edge, Coordinate3 At, double Limit)? Fit) Apply(
        BrepRecord input, BrepEdgeId[] picks, bool round, double width)
    {
        if (round)
        {
            var rounds = picks.Select(id => new BrepEdgeRound(id, width)).ToArray();
            var accepted = BrepOperations.TryRoundSelectedEdgesWithRefusal(input, rounds, out var result, out var faces, out var refusal);
            return (accepted, result, faces.ToArray(), refusal is BrepSelectedRoundRefusal.SeparateEndRailLeavesFace fit
                ? (fit.Edge, fit.EdgeMidpoint, fit.FitRadius) : null);
        }
        var setbacks = picks.Select(_ => width).ToArray();
        var chamfered = BrepOperations.TryBlendRunOutWithRefusal(input, picks, BrepBlendRunOutKind.Chamfer, setbacks,
            out var body, out var made, out var failure);
        return (chamfered, body, made.ToArray(), failure is { } distance ? (distance.Edge, distance.EdgeMidpoint, distance.RetrySetback) : null);
    }

    private static BrepRecord CreateStock(bool blockLeft = false)
    {
        static Brep Box(Vector3d at, double x, double y, double z) =>
            BrepPrimitives.CreateBox(Frame3d.Identity.Translate(at), x, y, z);
        var post = Brep.Boolean(Box(default, 50, 50, 4), Box(new(0, 0, 4), 10, 10, 30), BrepBooleanOperation.Union);
        var first = Brep.Boolean(post, Box(new(10, 10, -1), 5, 5, 6), BrepBooleanOperation.Difference);
        var second = Brep.Boolean(first, Box(new(40, 0, 4), 10, 10, 30), BrepBooleanOperation.Union);
        var body = Brep.Boolean(second, Box(new(37, 10, -1), 3, 5, 6), BrepBooleanOperation.Difference);
        if (blockLeft)
            body = Brep.Boolean(body, Box(new(10.5, 4, 4), 1, 2, 2), BrepBooleanOperation.Union);
        return BrepConverter.ToRecordWithRadialUses(body);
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

    private static BrepEdgeId[] Select(Brep body) =>
        [Pick(body, new(10, 5, 4)), Pick(body, new(40, 5, 4)), Pick(body, new(5, 10, 4)), Pick(body, new(45, 10, 4))];

    private static BrepEdgeId Pick(Brep body, Point3d point) => body.ClosestEdgeTo(point)?.Edge ??
        throw new InvalidOperationException("The original selections must remain searchable.");
}
