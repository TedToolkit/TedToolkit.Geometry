// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts rounded_pocket and a_pocket_floor_round_past_its_walls_keeps_its_refusal from solidcore-ops/tests/blend.rs.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class SelectedRoundClosedPocketWallLimitTests
{
    /// <summary>Identifies the limiting input wall when the complete floor round's rail would lie past the pocket opening.</summary>
    [Test]
    public async Task Should_report_the_closed_pocket_wall_height_for_an_oversize_floor_round()
    {
        var (record, body, floorEdges) = CreatePocket();
        var before = JsonSerializer.Serialize(record);
        var floor = Enumerable.Range(0, body.Faces.Length).Select(i => new BrepFaceId(i))
            .Single(id => body.GetFaceEdgeIds(id).ToHashSet().SetEquals(floorEdges));
        var opening = Enumerable.Range(0, body.Faces.Length).Select(i => new BrepFaceId(i))
            .Single(id => body.GetFace(id).Loops.Length == 2);

        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((15, 36, 24));
        await Assert.That(body.GetVolume(1e-10)).IsEqualTo(6600 + 4 * 6 * 64 * (1 - Math.PI / 4)).Within(1e-8);
        await Assert.That(body.Faces.ToArray().Count(face => face.SurfaceLabel is CylinderFaceLabel { Radius: 8 })).IsEqualTo(4);

        var accepted = BrepOperations.TryRoundSelectedEdgesWithRefusal(record, Picks(floorEdges, 7),
            out var rounded, out var faces, out var refusal);

        await Assert.That(accepted).IsFalse();
        await Assert.That(rounded).IsNull();
        await Assert.That(faces.IsEmpty).IsTrue();
        await Assert.That(refusal is BrepSelectedRoundRefusal.RailLeavesFace).IsTrue();
        var detail = (BrepSelectedRoundRefusal.RailLeavesFace)refusal!;
        await Assert.That(detail.Floor).IsEqualTo(floor);
        await Assert.That(detail.Opening).IsEqualTo(opening);
        await Assert.That(detail.WallHeight).IsEqualTo(6d).Within(1e-12);
        var wallEdges = body.GetFaceEdgeIds(detail.Wall).ToArray();
        await Assert.That(wallEdges.Intersect(floorEdges).Count()).IsEqualTo(1);
        await Assert.That(wallEdges.Intersect(body.GetFaceEdgeIds(opening).ToArray()).Count()).IsEqualTo(1);

        foreach (var control in new[] { Picks(floorEdges, 6), Picks(floorEdges, 5), Picks(floorEdges, 8.5), Picks(floorEdges[..^1], 7) })
        {
            _ = BrepOperations.TryRoundSelectedEdgesWithRefusal(record, control, out _, out _, out var other);
            await Assert.That(other is BrepSelectedRoundRefusal.RailLeavesFace).IsFalse();
        }
        await Assert.That(JsonSerializer.Serialize(record)).IsEqualTo(before);
    }

    private static (BrepRecord Record, Brep Body, BrepEdgeId[] FloorEdges) CreatePocket()
    {
        var plate = BrepPrimitives.CreateBox(Frame3d.Identity, 30, 30, 10);
        var cutter = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(5, 5, 4)), 20, 20, 10);
        var verticals = Edges(cutter).Where(id =>
        {
            var edge = cutter.GetEdge(id);
            return Math.Abs(At(edge, 0).Z - At(edge, 1).Z) == 10;
        }).ToArray();
        if (verticals.Length != 4 || !BrepOperations.TryRoundSelectedBoxEdges(BrepConverter.ToRecordWithRadialUses(cutter),
                Picks(verticals, 8), out var tool, out _))
            throw new InvalidOperationException("The rounded 20 by 20 pocket cutter could not be built.");

        var record = BrepOperations.Boolean(BrepConverter.ToRecordWithRadialUses(plate), tool,
            BrepBooleanOperation.Difference, Brep.DefaultTolerance);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        var floorEdges = Edges(body).Where(id =>
        {
            var edge = body.GetEdge(id);
            return new[] { 0d, .5, 1d }.All(fraction => Math.Abs(At(edge, fraction).Z - 4) < 1e-8);
        }).ToArray();
        if (floorEdges.Length != 8)
            throw new InvalidOperationException("The rounded pocket floor does not have the eight expected edges.");
        return (record, body, floorEdges);
    }

    private static IEnumerable<BrepEdgeId> Edges(Brep body) => Enumerable.Range(0, body.Edges.Length).Select(i => new BrepEdgeId(i));
    private static BrepEdgeRound[] Picks(IEnumerable<BrepEdgeId> edges, double radius) => edges.Select(id => new BrepEdgeRound(id, radius)).ToArray();
    private static Point3d At(BrepEdge edge, double fraction) => edge.Curve.Evaluate(edge.Interval.Evaluate(fraction));
}
