// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the cardinal zero-gap and separated original pocket and boss rails from SolidCore #23835.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class NativeTouchingPocketRoundRailsTests
{
    private const double Tolerance = 1e-8;

    [Test]
    [Arguments(1d, 1, 0, 0d)]
    [Arguments(1d, -1, 0, 0d)]
    [Arguments(1d, 0, 1, 0d)]
    [Arguments(1d, 0, -1, 0d)]
    [Arguments(.5d, 1, 0, 0d)]
    [Arguments(.5d, 0, -1, 0d)]
    [Arguments(1d, 1, 0, 1e-5)]
    [Arguments(1d, 1, 0, .25d)]
    public async Task Should_round_both_original_groups_and_splice_only_a_true_single_touch(double radius, int dx, int dy, double gap)
    {
        var (record, source, floor, bossCap, rounds) = Stock(radius, dx, dy, gap);
        var before = JsonSerializer.Serialize(record);
        await Assert.That(source.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(source.CheckOutwardSolid().IsOutward).IsTrue();
        var reversed = rounds.Reverse().ToArray();
        if (!source.TryRoundTouchingPocketRails(rounds, Tolerance, default, out var result, out var faces) ||
            !source.TryRoundTouchingPocketRails(reversed, Tolerance, default, out var reverse, out var otherFaces))
            throw new InvalidOperationException("The two groups must round from the same original strict pocket in either selection order.");
        await Assert.That(faces.SequenceEqual(Enumerable.Range(source.Faces.Length, 5).Select(i => new BrepFaceId(i)))).IsTrue();
        await Assert.That(otherFaces.SequenceEqual(faces)).IsTrue();
        var actual = BrepConverter.ToRecordWithRadialUses(result);
        var json = JsonSerializer.Serialize(actual);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(reverse))).IsEqualTo(json);
        if (!BrepOperations.TryRoundSelectedEdgesWithRefusal(record, rounds, out var portable, out var portableFaces, out var refusal) ||
            !BrepOperations.TryRoundSelectedEdges(record, reversed, out var otherPortable, out var otherIds))
            throw new InvalidOperationException($"The ordinary portable operation refused the original wall and boss groups: {refusal}.");
        await Assert.That(refusal).IsNull();
        await Assert.That(portableFaces.SequenceEqual(faces) && otherIds.SequenceEqual(faces)).IsTrue();
        var portableJson = JsonSerializer.Serialize(portable);
        await Assert.That(portableJson).IsEqualTo(json);
        await Assert.That(JsonSerializer.Serialize(otherPortable)).IsEqualTo(portableJson);
        var returned = JsonSerializer.Deserialize<BrepRecord>(portableJson) ?? throw new InvalidOperationException("The result must survive strict exchange.");
        BrepConverter.ValidateRecord(returned);
        returned.ValidateTopology(requireMatchingTrimParameters: true);
        var closed = BrepConverter.ToKernel(returned, validateTopology: true);
        await Assert.That(closed.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(closed.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(closed.GetMaterialCensus()).IsEqualTo((1, 0));
        var area = radius * radius * (1 - Math.PI / 4);
        var cube = radius * radius * radius;
        var expected = 90 * 90 * 8 - 40 * 40 * 5 + 125 * Math.PI + 160 * area - 4 * cube * (5d / 3 - Math.PI / 2) +
            Math.Tau * (5 * area + cube * (5d / 6 - Math.PI / 4));
        await Assert.That(closed.GetVolume(Tolerance)).IsEqualTo(expected).Within(2e-6);
        await Assert.That(ReferenceEquals(source.GetFace(floor).NurbsForm, result.GetFace(floor).NurbsForm)).IsTrue();
        await Assert.That(ReferenceEquals(source.GetFace(bossCap), result.GetFace(bossCap))).IsTrue();
        var held = source.GetFace(bossCap).Loops[0];
        await Assert.That(ReferenceEquals(source.GetLoop(held), result.GetLoop(held))).IsTrue();
        await Assert.That(JsonSerializer.Serialize(actual.Loops[held.Index])).IsEqualTo(JsonSerializer.Serialize(record.Loops[held.Index]));
        await Assert.That(result.GetFace(faces[^1]).SurfaceLabel is TorusFaceLabel { MinorRadius: var r } && r == radius).IsTrue();

        if (gap == 0)
        {
            var aligned = dx == 1;
            await Assert.That((closed.Faces.Length, closed.Edges.Length, closed.Vertices.Length, closed.Loops.Length))
                .IsEqualTo((18, aligned ? 38 : 39, aligned ? 23 : 24, 19));
            await Assert.That(closed.GetFace(floor).Loops.Length).IsEqualTo(1);
            var boundary = result.GetLoop(result.GetFace(floor).Loops[0]).Edges.ToArray();
            var starts = boundary.Select(Start).ToArray();
            var contact = starts.GroupBy(id => id).Single(group => group.Count() == 2).Key;
            var point = result.GetVertex(contact).Point;
            var hit = new Point3d(dx * (20 - radius), dy * (20 - radius), 3);
            await Assert.That(point.OffsetFrom(hit).Length).IsLessThanOrEqualTo(1e-12);

            var line = boundary.Select(use => result.GetEdge(use.Edge)).Where(edge =>
                edge.Curve is LineSegment3d && (edge.StartVertex == contact || edge.EndVertex == contact)).OrderBy(edge => edge.Interval.Min).ToArray();
            await Assert.That(line.Length).IsEqualTo(2);
            await Assert.That(ReferenceEquals(line[0].Curve, line[1].Curve)).IsTrue();
            await Assert.That((line[0].Interval.Min, line[0].Interval.Max, line[1].Interval.Min, line[1].Interval.Max))
                .IsEqualTo((0d, .5d, .5d, 1d));
            var circle = boundary.Select(use => result.GetEdge(use.Edge)).Where(edge =>
                edge.Curve is BSplineCurve && (edge.StartVertex == contact || edge.EndVertex == contact)).OrderBy(edge => edge.Interval.Min).ToArray();
            await Assert.That(circle.Length).IsEqualTo(aligned ? 1 : 2);
            if (aligned)
                await Assert.That((circle[0].StartVertex, circle[0].EndVertex)).IsEqualTo((contact, contact));
            else
            {
                await Assert.That(ReferenceEquals(circle[0].Curve, circle[1].Curve)).IsTrue();
                await Assert.That(circle[0].Interval.Max).IsEqualTo(circle[1].Interval.Min);
                await Assert.That((circle[0].EndVertex, circle[1].StartVertex)).IsEqualTo((contact, contact));
                await Assert.That(circle[0].StartVertex).IsEqualTo(circle[1].EndVertex);
            }

            BrepVertexId Start(BrepEdgeUse edgeUse)
            {
                var edge = result.GetEdge(edgeUse.Edge);
                return (edgeUse.IsReversed ? edge.EndVertex : edge.StartVertex) ?? throw new InvalidOperationException("A contact rail has endpoints.");
            }
        }
        else
        {
            await Assert.That((closed.Faces.Length, closed.Edges.Length, closed.Vertices.Length, closed.Loops.Length)).IsEqualTo((18, 37, 23, 20));
            await Assert.That(closed.GetFace(floor).Loops.Length).IsEqualTo(2);
        }
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(source))).IsEqualTo(before);
    }

    [Test]
    [Arguments(-1e-5)]
    [Arguments(-.25d)]
    public async Task Should_leave_a_real_overlap_to_the_separate_intersecting_rail_path(double gap)
    {
        var (record, source, _, _, rounds) = Stock(1, 1, 0, gap);
        var original = JsonSerializer.Serialize(record);
        await Assert.That(source.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(source.TryRoundTouchingPocketRails(rounds, Tolerance, default, out var result, out var made)).IsFalse();
        await Assert.That(result).IsNull();
        await Assert.That(made.Length).IsEqualTo(0);
        await Assert.That(BrepOperations.TryRoundSelectedEdgesWithRefusal(record, rounds, out var portable,
            out var portableFaces, out _)).IsFalse();
        await Assert.That(portable).IsNull();
        await Assert.That(portableFaces.Length).IsEqualTo(0);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(source))).IsEqualTo(original);
    }

    private static (BrepRecord Record, Brep Body, BrepFaceId Floor, BrepFaceId BossCap, BrepEdgeRound[] Rounds)
        Stock(double radius, int dx, int dy, double gap)
    {
        var plate = Box(new(-45, -45, 0), 90, 90, 8);
        var cutter = Box(new(-20, -20, 3), 40, 40, 8);
        var middle = 15 - 2 * radius - gap;
        var center = new Point3d(dx * middle, dy * middle, 2);
        var boss = BrepPrimitives.CreateCylinder(Frame3d.Identity.Translate(center.OffsetFrom(default)), 5, 6);
        var pocket = BrepOperations.Boolean(Record(plate), Record(cutter), BrepBooleanOperation.Difference)
            ?? throw new InvalidOperationException("The original pocket must subtract normally.");
        var original = BrepOperations.Boolean(pocket, Record(boss), BrepBooleanOperation.Union)
            ?? throw new InvalidOperationException("The unrounded original boss must join normally.");
        BrepConverter.ValidateRecord(original);
        original.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(original, validateTopology: true);
        Point3d[] picks = [new(20, 0, 3), new(-20, 0, 3), new(0, 20, 3), new(0, -20, 3),
            new(center.X - 5 * dy, center.Y + 5 * dx, 3)];
        var rounds = Array.ConvertAll(picks, point => new BrepEdgeRound(body.ClosestEdgeTo(point)?.Edge ??
            throw new InvalidOperationException("Each original guide must be found."), radius));
        var floor = body.GetRadialEdgeUses(rounds[^1].Edge).ToArray().Single(use => body.GetFace(use.Face).Plane is not null).Face;
        var rim = body.ClosestEdgeTo(new(center.X - 5 * dy, center.Y + 5 * dx, 8))?.Edge
            ?? throw new InvalidOperationException("The original upper rim must be found.");
        var cap = body.GetRadialEdgeUses(rim).ToArray().Single(use => body.GetFace(use.Face).SurfaceLabel is null).Face;
        return (original, body, floor, cap, rounds);

        static Brep Box(Point3d origin, double x, double y, double z) => BrepPrimitives.CreateBox(Frame3d.Identity.Translate(origin.OffsetFrom(default)), x, y, z);
        static BrepRecord Record(Brep input) => BrepConverter.ToRecordWithRadialUses(input);
    }
}
