// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class FlatSphereRimRoundTests
{
    private const double Reach = 1e-7;

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_round_the_complete_split_sphere_rim_and_keep_its_south_seam(bool reversed)
    {
        var source = await ReadStock();
        var snapshot = JsonSerializer.Serialize(source);
        var stock = BrepConverter.ToKernel(source, validateTopology: true);
        var sourceMeridian = stock.GetEdge(new(2));
        var oldPole = stock.GetVertex(sourceMeridian.StartVertex!.Value);
        var before = BrepConverter.ToRecordWithRadialUses(stock);
        await Assert.That(stock.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(InRegion(stock, new(.9, 1.2, .95), exterior: false)).IsTrue();
        BrepEdgeRound[] rounds = reversed ? [new(new(1), 1), new(new(0), 1)] : [new(new(0), 1), new(new(1), 1)];
        var accepted = BrepOperations.TryRoundSelectedEdges(source, rounds, out var portable, out var made);
        await Assert.That(accepted).IsTrue();
        await Assert.That(made.Length).IsEqualTo(2);
        var result = portable!;
        result.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(result, validateTopology: true);
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).Findings.ToArray()).IsEmpty();
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((4, 7, 5));
        var area = body.GetSurfaceArea(1e-8);
        var volume = body.GetVolume(1e-8);
        await Assert.That(area).IsEqualTo(44.427123590937484).Within(1e-5);
        await Assert.That(area).IsEqualTo(11 * Math.PI + Math.PI * Math.PI).Within(1e-5);
        await Assert.That(volume).IsEqualTo(26.925950776468493).Within(1e-5);
        await Assert.That(volume).IsEqualTo(7 * Math.PI + Math.PI * Math.PI / 2).Within(1e-5);
        await Assert.That(InRegion(body, new(.9, 1.2, .95), exterior: true)).IsTrue();
        await Assert.That(InRegion(body, new(.66, .88, .95), exterior: false)).IsTrue();
        await Assert.That(InRegion(body, new(0, 0, 1.05), exterior: true)).IsTrue();
        await Assert.That(InRegion(body, new(1.02, 1.36, -.5), exterior: false)).IsTrue();

        await Assert.That(body.Tolerance).IsEqualTo(stock.Tolerance);
        await Assert.That(JsonSerializer.Serialize(result.Faces[0].Surface)).IsEqualTo(JsonSerializer.Serialize(before.Faces[0].Surface));
        await Assert.That(JsonSerializer.Serialize(result.Faces[0].SurfaceLabel)).IsEqualTo(JsonSerializer.Serialize(before.Faces[0].SurfaceLabel));
        await Assert.That(JsonSerializer.Serialize(result.Faces[1])).IsEqualTo(JsonSerializer.Serialize(before.Faces[1]));
        var meridian = body.GetEdge(new(2));
        await Assert.That(meridian.Interval.Min).IsEqualTo(sourceMeridian.Interval.Min);
        await Assert.That(meridian.Interval.Max).IsEqualTo(.5).Within(1e-12);
        await Assert.That(body.GetVertex(meridian.StartVertex!.Value)).IsEqualTo(oldPole);
        await Assert.That(meridian.Tolerance).IsEqualTo(sourceMeridian.Tolerance);
        await Assert.That(SameMeridian(stock, body, meridian.Interval)).IsTrue();
        await Assert.That(body.TryBoundEdgeTrimGap(new(2), Reach, out _)).IsTrue();

        for (var i = 0; i < made.Length; i++)
        {
            var round = (TorusFaceLabel)body.GetFace(made[i]).SurfaceLabel!;
            await Assert.That(round.MajorRadius).IsEqualTo(1).Within(Reach);
            await Assert.That(round.MinorRadius).IsEqualTo(1).Within(Reach);
            await Assert.That(round.Frame.Origin.OffsetFrom(default).Length).IsLessThan(Reach);
            var guide = rounds[i].Edge;
            await Assert.That(body.GetEdge(guide).Interval).IsEqualTo(stock.GetEdge(guide).Interval);
            await Assert.That(Owners(body, guide).SequenceEqual(new[] { 0, made[i].Index })).IsTrue();
            var capRail = body.GetFaceEdgeIds(made[i]).ToArray()
                .Single(edge => Owners(body, edge).SequenceEqual(new[] { 1, made[i].Index }));
            await Assert.That(body.GetEdge(capRail).Interval).IsEqualTo(stock.GetEdge(guide).Interval);
            await Assert.That(HasRail(body, guide, 2, 0) && HasRail(body, capRail, 1, 1)).IsTrue();
            var capUse = body.GetRadialEdgeUses(capRail).ToArray().Single(use => use.Face.Index == 1);
            var capTrim = body.GetLoop(body.GetFace(capUse.Face).Loops[capUse.LoopIndex]).GetTrim(capUse.TrimIndex);
            await Assert.That(capTrim.UvCurve is HomogeneousBSplineCurve2d).IsTrue();
        }
        var shared = body.GetFaceEdgeIds(made[0]).ToArray().Intersect(body.GetFaceEdgeIds(made[1]).ToArray()).ToArray();
        await Assert.That(shared.Length).IsEqualTo(2);
        await Assert.That(shared.All(edge => body.TryBoundEdgeTrimGap(edge, Reach, out _))).IsTrue();
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(snapshot);
    }

    [Test]
    public async Task Should_refuse_when_the_round_consumes_the_sphere_offset()
    {
        var source = await ReadStock();
        var snapshot = JsonSerializer.Serialize(source);
        var accepted = BrepOperations.TryRoundSelectedEdges(source, [new(new(0), 2), new(new(1), 2)], out var portable, out var made);
        await Assert.That(accepted).IsFalse();
        await Assert.That(portable).IsNull();
        await Assert.That(made.IsEmpty).IsTrue();
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(snapshot);
    }

    private static bool SameMeridian(Brep before, Brep after, ParameterInterval kept)
    {
        BrepEdgeId id = new(2);
        var a = before.GetEdge(id);
        var b = after.GetEdge(id);
        var authored = before.GetRadialEdgeUses(id);
        var retained = after.GetRadialEdgeUses(id);
        if (authored.Length != 2 || !authored.SequenceEqual(retained))
            return false;
        foreach (var sample in new[] { 0d, .25, .5, .75, 1 })
        {
            var t = kept.Evaluate(sample);
            if (a.Curve.Evaluate(t).OffsetFrom(b.Curve.Evaluate(t)).Length > Reach)
                return false;
            foreach (var use in authored)
            {
                var original = before.GetLoop(before.GetFace(use.Face).Loops[use.LoopIndex]).GetTrim(use.TrimIndex).ParameterCurve;
                var moved = after.GetLoop(after.GetFace(use.Face).Loops[use.LoopIndex]).GetTrim(use.TrimIndex).ParameterCurve;
                if (moved.DomainStart != kept.Min || moved.DomainEnd != kept.Max ||
                    original.Evaluate(t).OffsetFrom(moved.Evaluate(t)).Length > Reach)
                    return false;
            }
        }
        return true;
    }

    private static bool HasRail(Brep body, BrepEdgeId id, double radius, double z)
    {
        var rail = body.GetEdge(id);
        return new[] { .125, .5, .875 }.All(fraction =>
        {
            var point = rail.Curve.Evaluate(rail.Interval.Evaluate(fraction));
            return Math.Abs(double.Hypot(point.X, point.Y) - radius) < Reach && Math.Abs(point.Z - z) < Reach;
        }) && body.TryBoundEdgeTrimGap(id, Reach, out _);
    }

    private static bool InRegion(Brep body, Point3d point, bool exterior) =>
        body.ClassifyPoint(point, includeBoundary: false).Region is { } region &&
        body.GetRegion(region).IsExterior == exterior && (exterior || !body.GetRegion(region).IsVoid);

    private static int[] Owners(Brep body, BrepEdgeId id) =>
        body.GetRadialEdgeUses(id).ToArray().Select(use => use.Face.Index).Order().ToArray();

    private static async Task<BrepRecord> ReadStock()
    {
        var bytes = await File.ReadAllBytesAsync(Path.Combine(AppContext.BaseDirectory, "Reference",
            "2752-fillet-rim-of-flat-cut-on-sphere.bodies.json.gz"));
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(bytes)))
            .IsEqualTo("4490C37E2FD413D1AE13A38F930458129534DA7B7DE7597A89CDCA486180DDF4");
        using var memory = new MemoryStream(bytes);
        using var gzip = new GZipStream(memory, CompressionMode.Decompress);
        using var json = await JsonDocument.ParseAsync(gzip);
        var record = BrepConverter.FromSolidCoreRecord(json.RootElement.GetProperty("b12"));
        record.ValidateTopology(requireMatchingTrimParameters: true);
        return record;
    }
}
