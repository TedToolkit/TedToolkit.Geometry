// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the ordered default mitres of the thin tab in SolidCore #16897.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class NativeThinMitredBossRoundTests
{
    private const double Tolerance = 1e-8;

    [Test]
    [Arguments(1.5)]
    [Arguments(2d)]
    [Arguments(3d)]
    public async Task Should_mitre_the_complete_tab_root_beyond_the_short_wall_ends(double radius)
    {
        var (authored, stock, guides) = ReadStock();
        var original = JsonSerializer.Serialize(authored);
        var plate = Enumerable.Range(0, stock.Faces.Length).Select(index => new BrepFaceId(index))
            .Single(id => stock.GetFace(id).Loops.Length == 2);
        var upright = new[] { new Point3d(-15, -1.5, 20), new(15, -1.5, 20), new(15, 1.5, 20), new(-15, 1.5, 20) }
            .Select(point => Pick(stock, point)).ToArray();
        var area = (1 - Math.PI / 4) * radius * radius;
        var moment = (5d / 6 - Math.PI / 4) * radius * radius * radius;
        var expected = 56250 + 66 * area + 8 * moment;
        await Assert.That(stock.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(stock.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(stock.GetVolume(1e-9)).IsEqualTo(56250d).Within(1e-8);

        string? forward = null;
        foreach (var order in new[] { guides, guides.Reverse().ToArray() })
        {
            var selection = order.Select(guide => new BrepEdgeRound(guide, radius)).ToArray();
            await Assert.That(stock.TryRoundMitredRectangularBossRoot(selection, Tolerance, default, out var candidate, out var added)).IsTrue();
            var rounded = candidate ?? throw new InvalidOperationException("The four native mitres must close as a solid.");
            await Assert.That(BrepOperations.TryRoundMitredRectangularBossRoot(authored, selection,
                out var output, out var portableFaces)).IsTrue();
            await Assert.That(portableFaces.SequenceEqual(added)).IsTrue();
            var portable = output ?? throw new InvalidOperationException("The explicit mitre must publish a portable solid.");
            var json = JsonSerializer.Serialize(portable);
            await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(rounded))).IsEqualTo(json);
            var readback = JsonSerializer.Deserialize<BrepRecord>(json) ?? throw new InvalidOperationException("Missing the strict result.");
            var body = Strict(readback);
            await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length, body.Loops.Length))
                .IsEqualTo((15, 32, 20, 16));
            await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
            await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();
            await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));
            await Assert.That(body.GetVolume(1e-9)).IsEqualTo(expected).Within(1e-6);
            await Assert.That(added.Select(id => id.Index).SequenceEqual(Enumerable.Range(11, 4))).IsTrue();
            await Assert.That(added.All(id => body.GetFace(id).SurfaceLabel is CylinderFaceLabel label && label.Radius == radius))
                .IsTrue();
            var corner = new Point3d(15 + .8 * radius, 1.5 + .8 * radius, 10.5 + .01 * radius);
            await Assert.That(Material(stock, corner)).IsFalse();
            await Assert.That(Material(body, corner)).IsTrue();
            await Assert.That(Material(body, new(15 + .95 * radius, 1.5 + .95 * radius, corner.Z))).IsFalse();

            foreach (var id in added)
            {
                var label = (CylinderFaceLabel)body.GetFace(id).SurfaceLabel!;
                var boundary = body.GetFaceEdgeIds(id);
                var related = boundary.Where(edge => body.GetRadialEdgeUses(edge).ToArray().Any(use => use.Face == plate)).ToArray();
                await Assert.That(related.Length).IsEqualTo(1);
                var baseEdge = body.GetEdge(related[0]);
                var width = Math.Abs(label.Frame.ZAxis.Y) > .5 ? 3 : 30;
                var baseStart = body.GetVertex(baseEdge.StartVertex!.Value).Point;
                var baseEnd = body.GetVertex(baseEdge.EndVertex!.Value).Point;
                await Assert.That(baseEnd.OffsetFrom(baseStart).Length).IsEqualTo(width + 2 * radius).Within(1e-11);
                var heldRail = boundary.Single(guides.Contains);
                var upper = body.GetEdge(heldRail);
                var upperStart = body.GetVertex(upper.StartVertex!.Value).Point;
                var upperEnd = body.GetVertex(upper.EndVertex!.Value).Point;
                await Assert.That(upperEnd.OffsetFrom(upperStart).Length).IsEqualTo(width).Within(1e-11);
                foreach (var edge in boundary)
                    await Assert.That(body.TryBoundEdgeTrimGap(edge, Tolerance, out _)).IsTrue();
            }

            for (var i = 0; i < stock.Faces.Length; i++)
                await Assert.That(JsonSerializer.Serialize(readback.Faces[i])).IsEqualTo(JsonSerializer.Serialize(authored.Faces[i]));
            var outer = authored.Faces[plate.Index].Loops[0];
            await Assert.That(JsonSerializer.Serialize(readback.Loops[outer])).IsEqualTo(JsonSerializer.Serialize(authored.Loops[outer]));
            foreach (var edge in upright)
            {
                var before = authored.Edges[edge.Index];
                var after = readback.Edges[edge.Index];
                var oldInterval = new ParameterInterval(before.Start, before.End);
                var keptInterval = new ParameterInterval(after.Start, after.End);
                await Assert.That(keptInterval.IsContainedBy(oldInterval) && keptInterval.Length < oldInterval.Length).IsTrue();
                await Assert.That(JsonSerializer.Serialize(after.Curve)).IsEqualTo(JsonSerializer.Serialize(before.Curve));
                await Assert.That((after.StartVertex, after.EndVertex, after.Tolerance))
                    .IsEqualTo((before.StartVertex, before.EndVertex, before.Tolerance));
                var previous = before.Uses ?? throw new InvalidOperationException("The original tab corner must retain both owner charts.");
                var current = after.Uses ?? throw new InvalidOperationException("The clipped corner must retain both owner charts.");
                foreach (var use in previous)
                {
                    var found = current.Single(other => other.Face == use.Face && other.IsUpper == use.IsUpper);
                    var oldTrim = Trim(authored, use);
                    var newTrim = Trim(readback, found);
                    await Assert.That(JsonSerializer.Serialize(newTrim.ParameterCurve)).IsEqualTo(JsonSerializer.Serialize(oldTrim.ParameterCurve));
                    await Assert.That(newTrim.ParameterInterval).IsEqualTo((TrimIntervalRecord?)new TrimIntervalRecord(keptInterval.Min, keptInterval.Max));
                }
            }
            if (forward is not null)
                await Assert.That(json).IsEqualTo(forward);
            forward = json;
            await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(stock))).IsEqualTo(original);
        }
    }

    [Test]
    public async Task Should_keep_the_existing_swept_turn_and_refuse_an_incomplete_or_attributed_mitre()
    {
        var (input, stock, guides) = ReadStock();
        var rounds = guides.Select(guide => new BrepEdgeRound(guide, 2)).ToArray();
        await Assert.That(BrepOperations.TryRoundSelectedEdgesWithRefusal(input, rounds, out var swept, out var faces, out var refusal)).IsTrue();
        await Assert.That(refusal).IsNull();
        var sweptBody = Strict(swept ?? throw new InvalidOperationException("The existing swept operation must stay available."));
        await Assert.That(faces.Count(id => sweptBody.GetFace(id).SurfaceLabel is TorusFaceLabel)).IsEqualTo(4);
        var area = (1 - Math.PI / 4) * 4;
        var moment = (5d / 6 - Math.PI / 4) * 8;
        await Assert.That(sweptBody.GetVolume(1e-9)).IsEqualTo(56250 + 66 * area + 2 * Math.PI * moment).Within(1e-6);
        var guide = guides[0].Index;
        var mass = input with { Edges = input.Edges.SetItem(guide, input.Edges[guide] with { MassAttribute = new(2, .5) }) };
        var attributed = Strict(mass);
        var snapshot = JsonSerializer.Serialize(mass);
        foreach (var attempt in new[] { (input, stock, rounds[..^1]), (mass, attributed, rounds) })
        {
            var before = JsonSerializer.Serialize(attempt.Item1);
            await Assert.That(attempt.Item2.TryRoundMitredRectangularBossRoot(attempt.Item3, Tolerance, default, out var result, out var added))
                .IsFalse();
            await Assert.That(result).IsNull();
            await Assert.That(added.Length).IsEqualTo(0);
            await Assert.That(BrepOperations.TryRoundMitredRectangularBossRoot(attempt.Item1, attempt.Item3,
                out var portable, out var portableFaces)).IsFalse();
            await Assert.That(portable).IsNull();
            await Assert.That(portableFaces.IsEmpty).IsTrue();
            await Assert.That(JsonSerializer.Serialize(attempt.Item1)).IsEqualTo(before);
        }
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(attributed))).IsEqualTo(snapshot);
    }

    private static (BrepRecord Record, Brep Body, BrepEdgeId[] Guides) ReadStock()
    {
        var plate = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(-40, -30, 0)), 80, 60, 10.5);
        var tab = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(-15, -1.5, 10.5)), 30, 3, 65);
        var record = BrepOperations.Boolean(BrepConverter.ToRecordWithRadialUses(plate), BrepConverter.ToRecordWithRadialUses(tab),
            BrepBooleanOperation.Union);
        var body = Strict(record);
        Point3d[] sites = [new(0, -1.5, 10.5), new(15, 0, 10.5), new(0, 1.5, 10.5), new(-15, 0, 10.5)];
        return (record, body, sites.Select(site => Pick(body, site)).ToArray());
    }

    private static Brep Strict(BrepRecord record)
    {
        BrepConverter.ValidateRecord(record);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        return BrepConverter.ToKernel(record, validateTopology: true);
    }

    private static BrepEdgeId Pick(Brep body, Point3d point) => body.ClosestEdgeTo(point)?.Edge ??
        throw new InvalidOperationException("The original tab edges must be selectable.");

    private static bool Material(Brep body, Point3d point) => body.ClassifyPoint(point, includeBoundary: false).Region is { } id &&
        !body.GetRegion(id).IsVoid;

    private static TrimRecord Trim(BrepRecord source, EdgeUseReferenceRecord use) =>
        source.Loops[source.Faces[use.Face].Loops[use.LoopIndex]].Trims[use.TrimIndex];
}
