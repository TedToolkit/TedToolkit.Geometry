// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays blend.rs::post_foot_blends_do_not_report_a_limit_with_an_obstructed_sweep at size 0.25.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class PostFootShortPostTests
{
    private const double Size = .25;

    [Test]
    [Arguments(false, 0, false)]
    [Arguments(false, 0, true)]
    [Arguments(true, 0, false)]
    [Arguments(true, 0, true)]
    [Arguments(false, 1, false)]
    [Arguments(false, 1, true)]
    [Arguments(false, 2, false)]
    [Arguments(false, 2, true)]
    public async Task Should_split_the_short_post_inside_its_original_first_clock_for_round_and_chamfer(bool rounded, int boss, bool reverse)
    {
        var input = MakeStock(rounded, boss);
        var stock = ReadStrict(input);
        await CheckBody(stock);
        var baseline = boss == 0 ? 12900d : 12904d;
        await Assert.That(stock.GetVolume(1e-9)).IsEqualTo(baseline).Within(3e-9);
        var snapshot = JsonSerializer.Serialize(input);
        var first = Pick(stock, new(10, 5, 4));
        var second = Pick(stock, new(5, 10, 4));
        BrepEdgeId[] pair = reverse ? [second, first] : [first, second];
        var lower = Pick(stock, new(10, 10, 4.5));
        var upper = Pick(stock, new(10, 10, 10));
        var original = stock.GetEdge(lower);
        var bottom = original.StartVertex is { } start && stock.GetVertex(start).Point == new Point3d(10, 10, 4)
            ? start : original.EndVertex ?? throw new InvalidOperationException("Expected the first post interval.");
        var held = original.StartVertex == bottom ? original.EndVertex : original.StartVertex;
        var originalWaypoint = held ?? throw new InvalidOperationException("Expected the held upper endpoint.");
        await Assert.That(stock.GetVertex(originalWaypoint).Point).IsEqualTo(new Point3d(10, 10, 5));
        if (!stock.TryPreparePostFootSeparateEnds(new(pair[0], Size), new(pair[1], Size), 5e-7, default, out var geometry))
            throw new InvalidOperationException("Expected both native rails before the first post waypoint.");
        await Assert.That(geometry.PostCorner.SequenceEqual([lower])).IsTrue();

        foreach (var round in new[] { true, false })
        {
            BrepRecord? result;
            BrepFaceId[] faces;
            if (round)
            {
                var requests = pair.Select(id => new BrepEdgeRound(id, Size)).ToArray();
                await Assert.That(BrepOperations.TryRoundSelectedEdgesWithRefusal(input, requests, out result, out var made, out var refusal))
                    .IsTrue();
                await Assert.That(refusal).IsNull();
                faces = made.ToArray();
            }
            else
            {
                await Assert.That(BrepOperations.TryBlendRunOutWithRefusal(input, pair, BrepBlendRunOutKind.Chamfer, [Size, Size],
                    out result, out var made, out var refusal)).IsTrue();
                await Assert.That(refusal).IsNull();
                faces = made.ToArray();
            }
            var exchanged = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(result)) ??
                throw new InvalidOperationException("The native short-post section must survive strict exchange.");
            var body = ReadStrict(exchanged);
            await CheckBody(body);
            var section = round ? 1 - Math.PI / 4 : .5;
            await Assert.That(body.GetVolume(1e-9)).IsEqualTo(baseline + 20 * section * Size * Size).Within(3e-6);
            await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length, body.Loops.Length))
                .IsEqualTo(boss == 0 ? (15, 41, 27, 16) : (20, 53, 35, 22));
            await Assert.That(faces.SequenceEqual([new BrepFaceId(stock.Faces.Length), new BrepFaceId(stock.Faces.Length + 1)])).IsTrue();
            await Assert.That(faces.All(id => round ? body.GetFace(id).SurfaceLabel is CylinderFaceLabel { Radius: Size } :
                body.GetFace(id).Plane is not null)).IsTrue();

            var seam = Pick(body, new(10, 10, 4.125));
            await Assert.That(seam.Index >= stock.Edges.Length).IsTrue();
            var newEdge = body.GetEdge(seam);
            await Assert.That(newEdge.StartVertex).IsEqualTo((BrepVertexId?)bottom);
            var contact = newEdge.EndVertex ?? throw new InvalidOperationException("Expected the new opening seam endpoint.");
            await Assert.That(body.GetVertex(contact).Point).IsEqualTo(new Point3d(10, 10, 4.25));
            await Assert.That(body.GetRadialEdgeUses(seam).ToArray().Select(use => use.Face).ToHashSet()
                .SetEquals([geometry.First.OpeningWall, geometry.Second.OpeningWall])).IsTrue();
            await Assert.That(body.TryBoundEdgeTrimGap(seam, 5e-7, out _)).IsTrue();

            var kept = body.GetEdge(lower);
            var oldEdge = input.Edges[lower.Index];
            var newLower = exchanged.Edges[lower.Index];
            await Assert.That(JsonSerializer.Serialize(newLower.Curve)).IsEqualTo(JsonSerializer.Serialize(oldEdge.Curve));
            await Assert.That(newLower.MassAttribute).IsEqualTo(oldEdge.MassAttribute);
            await Assert.That(newLower.Tolerance).IsEqualTo(oldEdge.Tolerance);
            var startClipped = original.StartVertex == bottom;
            await Assert.That(kept.StartVertex).IsEqualTo((BrepVertexId?)(startClipped ? contact : originalWaypoint));
            await Assert.That(kept.EndVertex).IsEqualTo((BrepVertexId?)(startClipped ? originalWaypoint : contact));
            await Assert.That(startClipped ? kept.Interval.Max : kept.Interval.Min)
                .IsEqualTo(startClipped ? original.Interval.Max : original.Interval.Min);
            await Assert.That(original.Interval.Min < kept.Interval.Midpoint && kept.Interval.Midpoint < original.Interval.Max).IsTrue();
            await Assert.That(body.TryBoundEdgeTrimGap(lower, 5e-7, out _)).IsTrue();
            await Assert.That(JsonSerializer.Serialize(exchanged.Vertices[originalWaypoint.Index]))
                .IsEqualTo(JsonSerializer.Serialize(input.Vertices[originalWaypoint.Index]));
            await Assert.That(JsonSerializer.Serialize(exchanged.Edges[upper.Index])).IsEqualTo(JsonSerializer.Serialize(input.Edges[upper.Index]));
            await AssertHeldTrims(lower, clipped: true);
            await AssertHeldTrims(upper, clipped: false);
            await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(snapshot);

            async Task AssertHeldTrims(BrepEdgeId edge, bool clipped)
            {
                var originalUses = input.Edges[edge.Index].Uses ?? throw new InvalidOperationException("Expected the source radial owners.");
                var heldUses = exchanged.Edges[edge.Index].Uses ?? throw new InvalidOperationException("Expected both held radial owners.");
                await Assert.That(heldUses.Select(use => (use.Face, use.IsUpper)).SequenceEqual(originalUses.Select(use => (use.Face, use.IsUpper))))
                    .IsTrue();
                for (var i = 0; i < originalUses.Length; i++)
                {
                    var prior = GetTrim(input, originalUses[i]);
                    var current = GetTrim(exchanged, heldUses[i]);
                    if (clipped)
                    {
                        await Assert.That(current.ParameterInterval).IsEqualTo((TrimIntervalRecord?)new TrimIntervalRecord(kept.Interval.Min, kept.Interval.Max));
                        current = current with { ParameterInterval = prior.ParameterInterval };
                    }
                    await Assert.That(JsonSerializer.Serialize(current)).IsEqualTo(JsonSerializer.Serialize(prior));
                }
            }
        }
    }

    private static TrimRecord GetTrim(BrepRecord body, EdgeUseReferenceRecord use) =>
        body.Loops[body.Faces[use.Face].Loops[use.LoopIndex]].Trims[use.TrimIndex];

    private static BrepRecord MakeStock(bool rounded, int boss)
    {
        static Brep Box(Vector3d origin, double x, double y, double z) =>
            BrepPrimitives.CreateBox(Frame3d.Identity.Translate(origin), x, y, z);
        var post = Brep.Boolean(Box(default, 50, 50, 4), Box(new(0, 0, 4), 10, 10, 30), BrepBooleanOperation.Union);
        var stock = Brep.Boolean(post, Box(new(10, 10, -1), 5, 5, 6), BrepBooleanOperation.Difference);
        if (boss != 0)
            stock = Brep.Boolean(stock, Box(boss == 1 ? new(10.5, 4, 4) : new(20, 20, 4), 1, 2, 2), BrepBooleanOperation.Union);
        var record = BrepConverter.ToRecordWithRadialUses(stock);
        var edge = Pick(stock, new(10, 10, 4.5)).Index;
        var waypoint = Enumerable.Range(0, record.Vertices.Length).Single(i => record.Vertices[i].Point == new Coordinate3(10, 10, 5));
        record = record with
        {
            Edges = record.Edges.SetItem(edge, record.Edges[edge] with { MassAttribute = new(2, .5) }),
            Vertices = record.Vertices.SetItem(waypoint, record.Vertices[waypoint] with { MassAttribute = new(3, .25) }),
        };
        if (rounded)
        {
            var vertex = Enumerable.Range(0, record.Vertices.Length).Single(i => record.Vertices[i].Point == new Coordinate3(10, 0, 4));
            var original = record.Vertices[vertex];
            record = record with { Vertices = record.Vertices.SetItem(vertex,
                original with { Point = original.Point with { X = Math.BitDecrement(original.Point.X) } }) };
        }
        return record;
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

    private static BrepEdgeId Pick(Brep body, Point3d point) => body.ClosestEdgeTo(point)?.Edge ??
        throw new InvalidOperationException("Expected the selected original edge or new seam.");
}
