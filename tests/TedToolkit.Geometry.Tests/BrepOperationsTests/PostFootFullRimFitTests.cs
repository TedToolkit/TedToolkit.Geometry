// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the exact radius retry in post_foot_blends_leave_the_body_intact_when_the_opening_is_too_short.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class PostFootFullRimFitTests
{
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_return_the_original_radius_limit_witness_and_accept_that_exact_retry(bool reverse)
    {
        var (stock, input) = ReadStock(blocked: false);
        var before = JsonSerializer.Serialize(input);
        var selection = Select(stock, 6, reverse);
        var accepted = BrepOperations.TryRoundSelectedEdgesWithRefusal(input, selection, out var failed, out var absent, out var refusal);
        await Assert.That(accepted).IsFalse();
        await Assert.That(failed).IsNull();
        await Assert.That(absent.IsEmpty).IsTrue();
        if (refusal is not BrepSelectedRoundRefusal.SeparateEndRailLeavesFace limit)
            throw new InvalidOperationException("The selected opening ends must report their proved common radius.");

        var edgeId = selection.OrderBy(round => round.Edge.Index).First().Edge;
        var edge = stock.GetEdge(edgeId);
        var midpoint = edge.Curve.Evaluate(edge.Interval.Midpoint);
        await Assert.That(limit.Edge).IsEqualTo(edgeId);
        await Assert.That(limit.EdgeMidpoint).IsEqualTo(new Coordinate3(midpoint.X, midpoint.Y, midpoint.Z));
        await Assert.That(limit.EdgeMidpoint).IsEqualTo(new Coordinate3(5, 10, 4));
        await Assert.That(limit.FitRadius).IsEqualTo(5d);
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(before);

        var legacy = BrepOperations.TryRoundSelectedEdges(input, selection, out var legacyBody, out var legacyFaces, out var tooSmall);
        await Assert.That(legacy).IsFalse();
        await Assert.That(legacyBody).IsNull();
        await Assert.That(legacyFaces.IsEmpty).IsTrue();
        await Assert.That(tooSmall).IsNull();

        var requested = selection.Select(round => new BrepEdgeRound(round.Edge, limit.FitRadius)).ToArray();
        var retry = BrepOperations.TryRoundSelectedEdgesWithRefusal(input, requested, out var result, out var faces, out var retryRefusal);
        await Assert.That(retry).IsTrue();
        await Assert.That(retryRefusal).IsNull();
        await Assert.That(faces.SequenceEqual([new BrepFaceId(13), new BrepFaceId(14)])).IsTrue();
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(before);
        if (result is null)
            throw new InvalidOperationException("The reported radius must round the original source without modification.");
        var portable = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(result)) ??
            throw new InvalidOperationException("The retry result must be portable.");
        portable.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(portable, validateTopology: true);
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length, body.Loops.Length)).IsEqualTo((15, 38, 24, 16));
        await Assert.That(body.GetVolume(1e-9)).IsEqualTo(13400d - 125 * Math.PI).Within(3e-6);
        foreach (var id in faces)
            await Assert.That(body.GetFace(id).SurfaceLabel is CylinderFaceLabel { Radius: 5 }).IsTrue();
    }

    [Test]
    [Arguments(true)]
    [Arguments(false)]
    public async Task Should_omit_the_radius_retry_when_the_limit_cannot_build_on_this_stock(bool blocked)
    {
        var (stock, input) = ReadStock(blocked);
        if (!blocked)
        {
            var rim = Pick(stock, new(12.5, 10, 4));
            input = input with { Edges = input.Edges.SetItem(rim.Index, input.Edges[rim.Index] with { MassAttribute = new(2, .5) }) };
        }
        input.ValidateTopology(requireMatchingTrimParameters: true);
        var snapshot = JsonSerializer.Serialize(input);
        foreach (var radius in new[] { 6d, 5d })
        {
            var accepted = BrepOperations.TryRoundSelectedEdgesWithRefusal(input, Select(stock, radius, reverse: false),
                out var rejected, out var faces, out var refusal);
            await Assert.That(accepted).IsFalse();
            await Assert.That(rejected).IsNull();
            await Assert.That(faces.IsEmpty).IsTrue();
            await Assert.That(refusal is BrepSelectedRoundRefusal.SeparateEndRailLeavesFace).IsFalse();
            await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(snapshot);
        }
    }

    private static (Brep Stock, BrepRecord Input) ReadStock(bool blocked)
    {
        static Brep Box(Vector3d origin, double x, double y, double z) =>
            BrepPrimitives.CreateBox(Frame3d.Identity.Translate(origin), x, y, z);
        var post = Brep.Boolean(Box(default, 50, 50, 4), Box(new(0, 0, 4), 10, 10, 30), BrepBooleanOperation.Union);
        var stock = Brep.Boolean(post, Box(new(10, 10, -1), 5, 5, 6), BrepBooleanOperation.Difference);
        if (blocked)
            stock = Brep.Boolean(stock, Box(new(10.5, 4, 4), 1, 2, 2), BrepBooleanOperation.Union);
        var record = BrepConverter.ToRecordWithRadialUses(stock);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        return (BrepConverter.ToKernel(record, validateTopology: true), record);
    }

    private static BrepEdgeRound[] Select(Brep stock, double radius, bool reverse)
    {
        var alongY = new BrepEdgeRound(Pick(stock, new(10, 5, 4)), radius);
        var alongX = new BrepEdgeRound(Pick(stock, new(5, 10, 4)), radius);
        return reverse ? [alongX, alongY] : [alongY, alongX];
    }

    private static BrepEdgeId Pick(Brep body, Point3d point) => Enumerable.Range(0, body.Edges.Length)
        .Select(i => new BrepEdgeId(i)).Single(id => body.ClosestPointOnEdge(id, point) is
            { Distance: <= 1e-8, EdgeParameter: { } t } && body.GetEdge(id).Interval is var range && range.Min < t && t < range.Max);
}
