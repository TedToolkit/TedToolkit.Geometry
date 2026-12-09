// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class CircularBossRootPairRoundTests
{
    private const double Reach = 1e-7;

    /// <summary>Verifies the archived two-piece R2 round, actual shared seam, and retained source clock and face owners.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_round_both_boss_root_arcs_and_keep_the_transverse_joint(bool reversed)
    {
        var source = await ReadStock();
        var snapshot = JsonSerializer.Serialize(source);
        var stock = BrepConverter.ToKernel(source, validateTopology: true);
        var normalized = BrepConverter.ToRecordWithRadialUses(stock);
        var native = BrepConverter.ToKernel(await Read("1207-fillet-bar-top-edge-after-boss-arc-round", "b17",
            "F63F2A62F7C093327C92B52392C372F410E2CD9A12CF81F9C3AD9874C3BB02CB"), validateTopology: true);
        await Assert.That(stock.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(native.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        int[] ids = reversed ? [9, 7] : [7, 9];
        var rounds = ids.Select(i => new BrepEdgeRound(new(i), 2)).ToArray();
        var accepted = BrepOperations.TryRoundSelectedEdges(source, rounds, out var result, out var made);
        await Assert.That(accepted).IsTrue();
        var portable = result!;
        portable.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(portable, validateTopology: true);
        var validation = body.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(validation.Findings.ToArray()).IsEmpty();
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((native.Faces.Length, native.Edges.Length, native.Vertices.Length));
        await Assert.That(body.GetVolume(1e-8)).IsEqualTo(native.GetVolume(1e-8)).Within(.001);
        await Assert.That(body.GetSurfaceArea(1e-8)).IsEqualTo(native.GetSurfaceArea(1e-8)).Within(.001);
        await Assert.That(body.Tolerance).IsEqualTo(stock.Tolerance);
        var witness = new Point3d(21, .3, 10.1);
        await Assert.That(Inside(stock, witness)).IsFalse();
        await Assert.That(Inside(body, witness)).IsTrue();
        await Assert.That(Inside(body, new(21.8, .3, 10.6))).IsFalse();

        await Assert.That(made.Length).IsEqualTo(2);
        await Assert.That(made[0] == made[1]).IsFalse();
        for (var i = 0; i < made.Length; i++)
        {
            var label = (TorusFaceLabel)body.GetFace(made[i]).SurfaceLabel!;
            await Assert.That(label.MajorRadius).IsEqualTo(22).Within(Reach);
            await Assert.That(label.MinorRadius).IsEqualTo(2).Within(Reach);
            await Assert.That(Owners(body, new(ids[i])).SequenceEqual(new[] { 5, made[i].Index }.Order())).IsTrue();
        }
        var shared = body.GetFaceEdgeIds(made[0]).ToArray().Intersect(body.GetFaceEdgeIds(made[1]).ToArray()).Single();
        await Assert.That(Owners(body, shared).SequenceEqual(made.Select(id => id.Index).Order())).IsTrue();
        await Assert.That(body.TryBoundEdgeTrimGap(shared, Reach, out _)).IsTrue();
        var oldJoint = stock.GetVertex(stock.GetEdge(new(7)).EndVertex!.Value).Point;
        var crossing = body.GetEdge(shared);
        var slice = crossing.Curve.Evaluate(crossing.Interval.Midpoint);
        await Assert.That(Math.Abs(slice.X * oldJoint.Y - slice.Y * oldJoint.X)).IsLessThan(Reach);
        await Assert.That(double.Hypot(double.Hypot(slice.X, slice.Y) - 22, slice.Z - 12)).IsEqualTo(2).Within(Reach);

        var seam = portable.Edges[13];
        await Assert.That(seam.Start).IsEqualTo(12).Within(Reach);
        await Assert.That(seam.End).IsEqualTo(normalized.Edges[13].End);
        await Assert.That(seam.NativeCarrier!.BareLineBasis).IsEqualTo(normalized.Edges[13].NativeCarrier!.BareLineBasis);
        await Assert.That(Owners(body, new(13)).SequenceEqual(new[] { 5, 5 })).IsTrue();
        await Assert.That(body.GetRadialEdgeUses(new(13))[0].IsUpper == body.GetRadialEdgeUses(new(13))[1].IsUpper).IsFalse();
        var innerFloorX = Math.Sqrt(22 * 22 - 15 * 15);
        await Assert.That(portable.Edges[0].End).IsEqualTo(1.2).Within(Reach);
        await Assert.That(portable.Edges[10].End).IsEqualTo(1.2).Within(Reach);
        await Assert.That(portable.Edges[1].End).IsEqualTo(1 - innerFloorX / 100).Within(Reach);
        await Assert.That(portable.Edges[8].Start).IsEqualTo(innerFloorX / 100).Within(Reach);
        foreach (var i in new[] { 12, 14 })
        {
            await Assert.That(JsonSerializer.Serialize(portable.Edges[i] with { Uses = null }))
                .IsEqualTo(JsonSerializer.Serialize(normalized.Edges[i] with { Uses = null }));
            await Assert.That(Owners(body, new(i)).SequenceEqual(Owners(stock, new(i)))).IsTrue();
        }
        foreach (var i in new[] { 0, 1, 7, 8, 9, 10, 13 })
            await Assert.That(body.TryBoundEdgeTrimGap(new(i), Reach, out _)).IsTrue();
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(snapshot);
    }

    /// <summary>Verifies that the retained-wall pair refuses once its new cylinder rail reaches the opposite rim.</summary>
    [Test]
    public async Task Should_refuse_when_the_pair_would_consume_the_cylinder_wall()
    {
        var source = await ReadStock();
        var snapshot = JsonSerializer.Serialize(source);
        var accepted = BrepOperations.TryRoundSelectedEdges(source, [new(new(7), 10), new(new(9), 10)], out var result, out var made);
        await Assert.That(accepted).IsFalse();
        await Assert.That(result).IsNull();
        await Assert.That(made.IsEmpty).IsTrue();
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(snapshot);
    }

    private static int[] Owners(Brep body, BrepEdgeId edge) => body.GetRadialEdgeUses(edge).ToArray().Select(use => use.Face.Index).Order().ToArray();

    private static bool Inside(Brep body, Point3d point) => body.ClassifyPoint(point, includeBoundary: false).Region is { } region &&
        body.GetRegion(region) is { IsExterior: false, IsVoid: false };

    private static Task<BrepRecord> ReadStock() => Read("1207-fillet-concave-arc-at-boss", "b12",
        "2B6979A5ECF8BF684237E4690932C275181233E67EB893528C90A370736E6FDC");

    private static async Task<BrepRecord> Read(string name, string key, string sha)
    {
        var bytes = await File.ReadAllBytesAsync(Path.Combine(AppContext.BaseDirectory, "Reference", name + ".bodies.json.gz"));
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(bytes))).IsEqualTo(sha);
        using var memory = new MemoryStream(bytes);
        using var gzip = new GZipStream(memory, CompressionMode.Decompress);
        using var json = await JsonDocument.ParseAsync(gzip);
        var record = BrepConverter.FromSolidCoreRecord(json.RootElement.GetProperty(key));
        record.ValidateTopology(requireMatchingTrimParameters: true);
        return record;
    }
}
