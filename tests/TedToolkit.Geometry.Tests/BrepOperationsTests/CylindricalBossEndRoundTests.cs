// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class CylindricalBossEndRoundTests
{
    /// <summary>Rounds the native bar guide through the cylinder and preserves the boss's authored seam and clocks.</summary>
    [Test]
    public async Task Should_round_the_straight_bar_edge_ending_on_a_periodic_boss()
    {
        var input = await ReadStock();
        var stock = BrepConverter.ToKernel(input, validateTopology: true);
        var fingerprint = JsonSerializer.Serialize(input);
        await Assert.That(stock.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        var guide = new BrepEdgeId(1);
        var edge = stock.GetEdge(guide);
        var midpoint = edge.Curve.Evaluate(edge.Interval.Midpoint);
        await Assert.That(midpoint.X).IsEqualTo(56.61437827766147).Within(1e-10);
        await Assert.That((midpoint.Y, midpoint.Z)).IsEqualTo((15d, 10d));

        await Assert.That(BrepOperations.TryRoundSelectedEdges(input, [new(guide, 2)], out var record, out var made)).IsTrue();
        var result = record ?? throw new InvalidOperationException("The pinned straight guide was refused.");
        result.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(result, validateTopology: true);
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((8, 18, 12));
        await Assert.That(body.GetVolume(1e-8)).IsEqualTo(49682.10580370255).Within(1e-3);
        await Assert.That(body.GetSurfaceArea(1e-8)).IsEqualTo(11573.039456992274).Within(1e-3);
        await Assert.That(Material(stock, new(80, 14.9, 9.9)) && !Material(body, new(80, 14.9, 9.9)) &&
            Material(body, new(10, 14, 9)) && Material(body, new(80, 13.05, 8.05))).IsTrue();

        var cylinder = new BrepFaceId(5);
        await Assert.That(JsonSerializer.Serialize(result.Faces[cylinder.Index])).IsEqualTo(JsonSerializer.Serialize(input.Faces[cylinder.Index]));
        var seam = new BrepEdgeId(13);
        await Assert.That((body.GetEdge(seam).Interval.Min, body.GetEdge(seam).Interval.Max)).IsEqualTo((10d, 20d));
        var originalUses = stock.GetRadialEdgeUses(seam).ToArray();
        var retainedUses = body.GetRadialEdgeUses(seam).ToArray();
        await Assert.That(retainedUses.Length).IsEqualTo(2);
        for (var i = 0; i < 2; i++)
        {
            await Assert.That(retainedUses[i].Face).IsEqualTo(cylinder);
            await Assert.That(retainedUses[i].IsUpper).IsEqualTo(originalUses[i].IsUpper);
            var original = input.Loops[input.Faces[cylinder.Index].Loops[originalUses[i].LoopIndex]].Trims[originalUses[i].TrimIndex];
            var held = result.Loops[result.Faces[cylinder.Index].Loops[retainedUses[i].LoopIndex]].Trims[retainedUses[i].TrimIndex];
            await Assert.That(JsonSerializer.Serialize(held)).IsEqualTo(JsonSerializer.Serialize(original));
        }

        var round = made.Single();
        var roundFace = body.GetFace(round);
        await Assert.That(roundFace.SurfaceLabel is CylinderFaceLabel { Radius: 2 }).IsTrue();
        var roundEdges = body.GetLoop(roundFace.Loops[0]).Edges.ToArray();
        var rib = roundEdges.Single(use => body.GetRadialEdgeUses(use.Edge).ToArray().Any(other => other.Face == cylinder));
        foreach (var use in roundEdges)
            await Assert.That(body.TryBoundEdgeTrimGap(use.Edge, 1e-8, out _)).IsTrue();
        await Assert.That(body.GetRadialEdgeUses(rib.Edge).Length).IsEqualTo(2);

        await CheckRetainedClock(0, .8);
        await CheckRetainedClock(9, .07500287803786092);
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(fingerprint);

        async Task CheckRetainedClock(int index, double end)
        {
            var authored = input.Edges[index];
            var clipped = result.Edges[index];
            await Assert.That(clipped.Start).IsEqualTo(authored.Start);
            await Assert.That(clipped.End).IsEqualTo(end).Within(1e-11);
            await Assert.That(JsonSerializer.Serialize(clipped.Curve)).IsEqualTo(JsonSerializer.Serialize(authored.Curve));
            foreach (var use in body.GetRadialEdgeUses(new(index)).ToArray())
            {
                var face = body.GetFace(use.Face);
                var trim = body.GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex).ParameterCurve;
                await Assert.That((trim.DomainStart, trim.DomainEnd)).IsEqualTo((clipped.Start, clipped.End));
            }
        }
    }

    /// <summary>Leaves the native stock intact when the selected radius reaches its opposite support.</summary>
    [Test]
    public async Task Should_refuse_a_boss_end_round_that_reaches_the_floor()
    {
        var input = await ReadStock();
        var before = JsonSerializer.Serialize(input);
        await Assert.That(BrepOperations.TryRoundSelectedEdges(input, [new(new(1), 11)], out var result, out var made)).IsFalse();
        await Assert.That(result is null && made.IsEmpty).IsTrue();
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(before);
    }

    private static bool Material(Brep body, Point3d point) => body.ClassifyPoint(point).Region is { } region &&
        !body.GetRegion(region).IsVoid;

    private static async Task<BrepRecord> ReadStock()
    {
        const string name = "1207-fillet-concave-arc-at-boss.bodies.json.gz";
        var bytes = await File.ReadAllBytesAsync(Path.Combine(AppContext.BaseDirectory, "Reference", name));
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(bytes)))
            .IsEqualTo("2B6979A5ECF8BF684237E4690932C275181233E67EB893528C90A370736E6FDC");
        using var compressed = new GZipStream(new MemoryStream(bytes), CompressionMode.Decompress);
        using var archive = await JsonDocument.ParseAsync(compressed);
        var source = BrepConverter.FromSolidCoreRecord(archive.RootElement.GetProperty("b12"));
        source.ValidateTopology(requireMatchingTrimParameters: true);
        return source;
    }
}
