// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays blend.rs::post_foot_blends_certify_the_limit_with_a_rounded_vertex.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class PostFootRoundedVertexFitTests
{
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_certify_the_native_radius_limit_and_retry_from_the_same_rounded_record(bool reverse)
    {
        var source = CreateStock();
        var input = RoundVertex(source, out var originalVertex);
        var snapshot = JsonSerializer.Serialize(input);
        var stock = ReadStrict(input);
        await Assert.That(input.Vertices[originalVertex].Point).IsEqualTo(new Coordinate3(Math.BitDecrement(10d), 0, 4));
        await Assert.That(input.Vertices[originalVertex].Tolerance).IsEqualTo(source.Vertices[originalVertex].Tolerance);
        await Assert.That(input.Edges == source.Edges && input.Loops == source.Loops && input.Faces == source.Faces).IsTrue();
        await Assert.That(stock.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(stock.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(stock.GetVolume(1e-9)).IsEqualTo(12900d);

        var selected = Select(stock, 6, reverse);
        var accepted = BrepOperations.TryRoundSelectedEdgesWithRefusal(input, selected, out var rejected, out var absent, out var refusal);
        await Assert.That(accepted).IsFalse();
        await Assert.That(rejected).IsNull();
        await Assert.That(absent.IsEmpty).IsTrue();
        if (refusal is not BrepSelectedRoundRefusal.SeparateEndRailLeavesFace limit)
            throw new InvalidOperationException("Expected the proved common opening radius.");
        await Assert.That(limit.Edge).IsEqualTo(Pick(stock, new(5, 10, 4)));
        await Assert.That(limit.EdgeMidpoint).IsEqualTo(new Coordinate3(5, 10, 4));
        await Assert.That(limit.FitRadius).IsEqualTo(5d);
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(snapshot);

        var retry = selected.Select(round => new BrepEdgeRound(round.Edge, limit.FitRadius)).ToArray();
        accepted = BrepOperations.TryRoundSelectedEdgesWithRefusal(input, retry, out var result, out var faces, out var retryRefusal);
        await Assert.That(accepted).IsTrue();
        await Assert.That(retryRefusal).IsNull();
        await Assert.That(faces.SequenceEqual([new BrepFaceId(13), new BrepFaceId(14)])).IsTrue();
        var portable = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(result)) ??
            throw new InvalidOperationException("The original record must support the reported radius.");
        var body = ReadStrict(portable);
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length, body.Loops.Length)).IsEqualTo((15, 38, 24, 16));
        await Assert.That(body.GetVolume(1e-9)).IsEqualTo(13400d - 125 * Math.PI).Within(3e-6);
        foreach (var face in faces)
            await Assert.That(body.GetFace(face).SurfaceLabel is CylinderFaceLabel { Radius: 5 }).IsTrue();
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(snapshot);
    }

    [Test]
    [Arguments(false, false)]
    [Arguments(false, true)]
    [Arguments(true, false)]
    [Arguments(true, true)]
    public async Task Should_refuse_an_unbound_original_carrier_or_trim_even_inside_the_vertex_zone(bool changeTrim, bool reverse)
    {
        var source = CreateStock();
        var stock = ReadStrict(source);
        var guide = Pick(stock, new(10, 5, 4));
        var input = RoundVertex(source, out var vertex);
        var edge = input.Edges[guide.Index];
        if (edge.StartVertex != vertex && edge.EndVertex != vertex)
            throw new InvalidOperationException("Expected the guide's original far endpoint.");
        var atStart = edge.StartVertex == vertex;
        if (changeTrim)
        {
            var otherGuide = source.Edges[Pick(stock, new(5, 10, 4)).Index];
            var otherOwners = otherGuide.Uses ?? throw new InvalidOperationException("Expected authored radial owners.");
            var owners = edge.Uses ?? throw new InvalidOperationException("Expected authored radial owners.");
            var use = owners.Single(candidate => otherOwners.Any(other => other.Face == candidate.Face));
            var loopId = input.Faces[use.Face].Loops[use.LoopIndex];
            var loop = input.Loops[loopId];
            var trim = loop.Trims[use.TrimIndex];
            if (trim.ParameterCurve is not SegmentRecord parameters)
                throw new InvalidOperationException("Expected the source floor's bounded affine trim.");
            var changed = trim with { ParameterCurve = DecrementEndpoint(parameters, atStart) };
            input = input with { Loops = input.Loops.SetItem(loopId, loop with { Trims = loop.Trims.SetItem(use.TrimIndex, changed) }) };
        }
        else
        {
            if (edge.Curve is not SegmentRecord carrier)
                throw new InvalidOperationException("Expected the original guide carrier.");
            input = input with { Edges = input.Edges.SetItem(guide.Index, edge with { Curve = DecrementEndpoint(carrier, atStart) }) };
        }
        await AssertNoClaim(input, reverse);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_refuse_the_radius_limit_when_the_rounded_source_has_an_occupied_corridor(bool reverse)
    {
        var input = RoundVertex(CreateStock(blocked: true), out _);
        await AssertNoClaim(input, reverse);
    }

    private static async Task AssertNoClaim(BrepRecord input, bool reverse)
    {
        var stock = ReadStrict(input);
        await Assert.That(stock.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(stock.CheckOutwardSolid().IsOutward).IsTrue();
        var snapshot = JsonSerializer.Serialize(input);
        foreach (var radius in new[] { 6d, 5d })
        {
            var accepted = BrepOperations.TryRoundSelectedEdgesWithRefusal(input, Select(stock, radius, reverse),
                out var rejected, out var faces, out var refusal);
            await Assert.That(accepted).IsFalse();
            await Assert.That(rejected).IsNull();
            await Assert.That(faces.IsEmpty).IsTrue();
            await Assert.That(refusal is BrepSelectedRoundRefusal.SeparateEndRailLeavesFace).IsFalse();
            await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(snapshot);
        }
    }

    private static SegmentRecord DecrementEndpoint(SegmentRecord segment, bool atStart) => atStart
        ? segment with { Start = segment.Start with { X = Math.BitDecrement(segment.Start.X) } }
        : segment with { End = segment.End with { X = Math.BitDecrement(segment.End.X) } };

    private static BrepRecord RoundVertex(BrepRecord source, out int vertex)
    {
        var point = new Coordinate3(10, 0, 4);
        vertex = Enumerable.Range(0, source.Vertices.Length).Single(i => source.Vertices[i].Point == point);
        var moved = source.Vertices[vertex] with { Point = point with { X = Math.BitDecrement(point.X) } };
        return source with { Vertices = source.Vertices.SetItem(vertex, moved) };
    }

    private static BrepRecord CreateStock(bool blocked = false)
    {
        static Brep Box(Vector3d origin, double x, double y, double z) =>
            BrepPrimitives.CreateBox(Frame3d.Identity.Translate(origin), x, y, z);
        var post = Brep.Boolean(Box(default, 50, 50, 4), Box(new(0, 0, 4), 10, 10, 30), BrepBooleanOperation.Union);
        var stock = Brep.Boolean(post, Box(new(10, 10, -1), 5, 5, 6), BrepBooleanOperation.Difference);
        if (blocked)
            stock = Brep.Boolean(stock, Box(new(10.5, 4, 4), 1, 2, 2), BrepBooleanOperation.Union);
        return BrepConverter.ToRecordWithRadialUses(stock);
    }

    private static Brep ReadStrict(BrepRecord record)
    {
        BrepConverter.ValidateRecord(record);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        return BrepConverter.ToKernel(record, validateTopology: true);
    }

    private static BrepEdgeRound[] Select(Brep stock, double radius, bool reverse)
    {
        var first = new BrepEdgeRound(Pick(stock, new(10, 5, 4)), radius);
        var second = new BrepEdgeRound(Pick(stock, new(5, 10, 4)), radius);
        return reverse ? [second, first] : [first, second];
    }

    private static BrepEdgeId Pick(Brep body, Point3d point) => Enumerable.Range(0, body.Edges.Length)
        .Select(i => new BrepEdgeId(i)).Single(id => body.ClosestPointOnEdge(id, point) is
            { Distance: <= 1e-8, EdgeParameter: { } t } && body.GetEdge(id).Interval is var range && range.Min < t && t < range.Max);
}
