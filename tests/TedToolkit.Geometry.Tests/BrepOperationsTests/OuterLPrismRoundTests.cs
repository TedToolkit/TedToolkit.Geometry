// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class OuterLPrismRoundTests
{
    private const double Reach = 1e-7;
    private static BrepEdgeId Guide => new(13);

    [Test]
    public async Task Should_round_the_outer_bend_concentric_to_the_retained_inner_bend()
    {
        var source = await ReadStock();
        var fingerprint = JsonSerializer.Serialize(source);
        var stock = BrepConverter.ToKernel(source, validateTopology: true);
        var normalized = BrepConverter.ToRecordWithRadialUses(stock);
        var oldGuide = stock.GetEdge(Guide);
        await Assert.That(stock.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(oldGuide.Curve.Evaluate(oldGuide.Interval.Midpoint)).IsEqualTo(new Point3d(0, 10, 0));
        await Assert.That(Inside(stock, new(1, 9, 1), exterior: false)).IsTrue();

        var accepted = BrepOperations.TryRoundSelectedEdges(source, [new(Guide, 8)], out var result, out var made);
        await Assert.That(accepted).IsTrue();
        await Assert.That(made.Length).IsEqualTo(1);
        var portable = result!;
        portable.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(portable, validateTopology: true);
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).Findings.ToArray()).IsEmpty();
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((10, 24, 16));
        var area = body.GetSurfaceArea(1e-8);
        var volume = body.GetVolume(1e-8);
        var section = 375 - 55 * (1 - Math.PI / 4);
        await Assert.That(area).IsEqualTo(3831.9689898738143).Within(1e-5);
        await Assert.That(area).IsEqualTo(2 * section + 20 * (138 + 5.5 * Math.PI)).Within(1e-5);
        await Assert.That(volume).IsEqualTo(7263.937979821392).Within(1e-5);
        await Assert.That(volume).IsEqualTo(20 * section).Within(1e-5);
        await Assert.That(Inside(body, new(1, 9, 1), exterior: true)).IsTrue();
        await Assert.That(Inside(body, new(3.5, 9, 3.5), exterior: false)).IsTrue();
        await Assert.That(Inside(body, new(6, 9, 6), exterior: true)).IsTrue();
        await Assert.That(Inside(body, new(20, 9, 2.5), exterior: false)).IsTrue();
        await Assert.That(body.Tolerance).IsEqualTo(stock.Tolerance);

        var outer = (CylinderFaceLabel)body.GetFace(made[0]).SurfaceLabel!;
        var inner = (CylinderFaceLabel)body.GetFace(new(0)).SurfaceLabel!;
        await Assert.That(outer.Radius).IsEqualTo(8).Within(Reach);
        await Assert.That(inner.Radius).IsEqualTo(3).Within(Reach);
        await Assert.That(outer.Frame.Origin.OffsetFrom(inner.Frame.Origin).Cross(inner.Frame.ZAxis).Length).IsLessThan(Reach);
        await Assert.That(outer.Frame.ZAxis.Cross(inner.Frame.ZAxis).Length).IsLessThan(Reach);
        await Assert.That(HasRail(body, made[0], 0, 8) && HasRail(body, made[0], 8, 0)).IsTrue();
        await Assert.That(HasRail(body, new(0), 5, 8) && HasRail(body, new(0), 8, 5)).IsTrue();
        await Assert.That(JsonSerializer.Serialize(portable.Faces[0])).IsEqualTo(JsonSerializer.Serialize(normalized.Faces[0]));

        var newGuide = body.GetEdge(Guide);
        await Assert.That(newGuide.Interval).IsEqualTo(oldGuide.Interval);
        await Assert.That(newGuide.Tolerance).IsEqualTo(oldGuide.Tolerance);
        foreach (var vertex in new[] { oldGuide.StartVertex!.Value, oldGuide.EndVertex!.Value })
            await Assert.That(body.GetVertex(vertex).Tolerance).IsEqualTo(stock.GetVertex(vertex).Tolerance);
        var shortened = new Dictionary<int, (double A, double B)> { [6] = (.2, 1), [7] = (.2, 1), [14] = (0, .8), [15] = (.2, 1) };
        for (var i = 0; i < source.Edges.Length; i++)
        {
            if (i == Guide.Index)
                continue;
            var before = normalized.Edges[i];
            var after = portable.Edges[i];
            if (shortened.TryGetValue(i, out var clock))
            {
                await Assert.That(after.Start).IsEqualTo(clock.A).Within(Reach);
                await Assert.That(after.End).IsEqualTo(clock.B).Within(Reach);
                await Assert.That(after.Tolerance).IsEqualTo(before.Tolerance);
                await Assert.That(body.TryBoundEdgeTrimGap(new(i), Reach, out _)).IsTrue();
            }
            else
            {
                await Assert.That(JsonSerializer.Serialize(after with { Uses = null }))
                    .IsEqualTo(JsonSerializer.Serialize(before with { Uses = null }));
            }
            await Assert.That(HasRetainedUses(stock, body, new(i), shortened.ContainsKey(i))).IsTrue();
        }
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(fingerprint);
    }

    [Test]
    public async Task Should_refuse_when_outer_round_crosses_the_ends_of_both_legs()
    {
        var source = await ReadStock();
        var fingerprint = JsonSerializer.Serialize(source);
        var accepted = BrepOperations.TryRoundSelectedEdges(source, [new(Guide, 41)], out var result, out var made);
        await Assert.That(accepted).IsFalse();
        await Assert.That(result).IsNull();
        await Assert.That(made.IsEmpty).IsTrue();
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(fingerprint);
    }

    private static bool HasRetainedUses(Brep source, Brep result, BrepEdgeId id, bool shortened)
    {
        var before = source.GetRadialEdgeUses(id);
        var after = result.GetRadialEdgeUses(id);
        if (before.Length != after.Length)
            return false;
        var clock = result.GetEdge(id).Interval;
        for (var i = 0; i < before.Length; i++)
        {
            var old = before[i];
            var kept = after[i];
            if (old.Face != kept.Face || old.LoopIndex != kept.LoopIndex || old.IsUpper != kept.IsUpper)
                return false;
            var t0 = source.GetLoop(source.GetFace(old.Face).Loops[old.LoopIndex]).GetTrim(old.TrimIndex);
            var t1 = result.GetLoop(result.GetFace(kept.Face).Loops[kept.LoopIndex]).GetTrim(kept.TrimIndex);
            if (t0.IsReversed != t1.IsReversed || t1.ParameterCurve.DomainStart != clock.Min || t1.ParameterCurve.DomainEnd != clock.Max)
                return false;
            foreach (var sample in new[] { 0d, .25, .67, 1 })
            {
                var parameter = clock.Evaluate(sample);
                if (!(t0.ParameterCurve.Evaluate(parameter).OffsetFrom(t1.ParameterCurve.Evaluate(parameter)).Length <=
                      (shortened ? Reach : 0)))
                    return false;
            }
        }
        return true;
    }

    private static bool HasRail(Brep body, BrepFaceId round, double x, double z)
    {
        var p = new Point3d(x, 0, z);
        var q = new Point3d(x, 20, z);
        foreach (var id in body.GetFaceEdgeIds(round))
        {
            var edge = body.GetEdge(id);
            if (edge.StartVertex is not { } a || edge.EndVertex is not { } b)
                continue;
            var start = body.GetVertex(a).Point;
            var end = body.GetVertex(b).Point;
            if ((Near(start, p) && Near(end, q)) || (Near(start, q) && Near(end, p)))
                return body.GetRadialEdgeUses(id) is [var first, var last] && first.Face != last.Face &&
                    body.TryBoundEdgeTrimGap(id, Reach, out _);
        }
        return false;

        static bool Near(Point3d a, Point3d b) => a.OffsetFrom(b).Length <= Reach;
    }

    private static bool Inside(Brep body, Point3d point, bool exterior) =>
        body.ClassifyPoint(point, includeBoundary: false).Region is { } region &&
        body.GetRegion(region).IsExterior == exterior && (exterior || !body.GetRegion(region).IsVoid);

    private static async Task<BrepRecord> ReadStock()
    {
        var bytes = await File.ReadAllBytesAsync(Path.Combine(AppContext.BaseDirectory, "Reference",
            "every-l-bracket-both-bends-r3-r8-concentric.bodies.json.gz"));
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(bytes)))
            .IsEqualTo("C90AF4635E9F1A4A8BAAF2DABD3DCF9EA04CD7EB85B3B33A41E810F2F6D88554");
        using var memory = new MemoryStream(bytes);
        using var gzip = new GZipStream(memory, CompressionMode.Decompress);
        using var json = await JsonDocument.ParseAsync(gzip);
        var record = BrepConverter.FromSolidCoreRecord(json.RootElement.GetProperty("b17"));
        record.ValidateTopology(requireMatchingTrimParameters: true);
        return record;
    }
}
