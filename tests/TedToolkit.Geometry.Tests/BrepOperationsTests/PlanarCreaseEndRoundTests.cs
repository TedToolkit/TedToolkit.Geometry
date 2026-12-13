// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors

using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class PlanarCreaseEndRoundTests
{
    /// <summary>Rounds #15437 until its first contact rail reaches the original crease beside the drafted side.</summary>
    [Test]
    public async Task Should_end_the_round_on_the_crease_beside_the_drafted_side()
    {
        const string name = "15437-fillet-round-ends-at-crease-beside-drafted-side.bodies.json.gz";
        var bytes = await File.ReadAllBytesAsync(Path.Combine(AppContext.BaseDirectory, "Reference", name));
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(bytes)))
            .IsEqualTo("544D03B68908046D3517A35837318A99A469E1C621B30A365641E3B15601D64D");
        using var compressed = new GZipStream(new MemoryStream(bytes), CompressionMode.Decompress);
        using var archive = await JsonDocument.ParseAsync(compressed);
        var stock = BrepConverter.FromSolidCoreRecord(archive.RootElement.GetProperty("b13"));
        var snapshot = JsonSerializer.Serialize(stock);
        var source = BrepConverter.ToKernel(stock, validateTopology: true);
        await Assert.That(source.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        var normalized = BrepConverter.ToRecordWithRadialUses(source);

        var accepted = BrepOperations.TryRoundSelectedEdges(stock, [new(new(12), 2.6)], out var rounded, out var made);
        await Assert.That(accepted).IsTrue();
        await Assert.That(made.Length).IsEqualTo(1);
        var portable = rounded!;
        portable.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(portable, validateTopology: true);
        await Assert.That(result.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(result.CheckOutwardSolid().Status).IsEqualTo(BrepSolidCheckStatus.Outward);
        await Assert.That((result.Faces.Length, result.Edges.Length, result.Vertices.Length)).IsEqualTo((9, 20, 13));
        await Assert.That(result.GetVolume(1e-8)).IsEqualTo(459.948908845).Within(1.5e-6);
        var cylinder = (CylinderFaceLabel)result.GetFace(made[0]).SurfaceLabel!;
        await Assert.That(cylinder.Radius).IsEqualTo(2.6).Within(1e-10);

        foreach (var (x, y, z) in new[]
        {
            (.8, 7.403563209638108, 0d), (.6642992261659365, 10.007111776203635, 2.5893250141582587),
            (6d, 7.131042757366293, .2725204522718144), (6d, 9.727479547728185, 2.8689572426337064),
        })
        {
            var point = new Point3d(x, y, z);
            await Assert.That(result.Vertices.ToArray().Count(vertex => vertex.Point.OffsetFrom(point).Length <= 1e-8)).IsEqualTo(1);
        }
        var cap = result.GetFace(new(8)).Plane!;
        var crease = new Point3d(.8, 10, 0);
        await Assert.That(Math.Abs(crease.OffsetFrom(cap.Origin).Dot(cap.Normal))).IsLessThan(1e-8);
        await Assert.That(Math.Abs(cap.Normal.Dot(new(Math.Cos(Math.PI / 60), 0, Math.Sin(Math.PI / 60))))).IsEqualTo(1).Within(1e-10);

        // The continuation stays sharp and every shortened bare line uses its original interval coordinates.
        await Assert.That(JsonSerializer.Serialize(portable.Edges[10] with { Uses = null }))
            .IsEqualTo(JsonSerializer.Serialize(normalized.Edges[10] with { Uses = null }));
        foreach (var i in new[] { 11, 13, 14 })
        {
            var old = source.GetEdge(new(i));
            var kept = result.GetEdge(new(i));
            await Assert.That(kept.Interval.IsContainedBy(old.Interval) && kept.Interval.Length < old.Interval.Length).IsTrue();
            var sourceCarrier = normalized.Edges[i].NativeCarrier;
            var shortenedCarrier = portable.Edges[i].NativeCarrier;
            await Assert.That(shortenedCarrier?.Kind).IsEqualTo(sourceCarrier?.Kind);
            await Assert.That(shortenedCarrier?.BareLineBasis).IsEqualTo(sourceCarrier?.BareLineBasis);
            if (sourceCarrier is not null && shortenedCarrier is not null)
                await Assert.That(shortenedCarrier.FormFingerprint).IsNotEqualTo(sourceCarrier.FormFingerprint);
            await Assert.That(old.Curve.Evaluate(kept.Interval.Midpoint).OffsetFrom(
                kept.Curve.Evaluate(kept.Interval.Midpoint)).Length).IsLessThan(1e-8);
        }
        await Assert.That(JsonSerializer.Serialize(stock)).IsEqualTo(snapshot);
    }
}
