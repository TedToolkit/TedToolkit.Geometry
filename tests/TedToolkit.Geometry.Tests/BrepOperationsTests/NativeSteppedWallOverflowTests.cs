// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors

using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class NativeSteppedWallOverflowTests
{
    /// <summary>Continues the native R5 wall round to the inner crease and preserves the ledge's authored imprint.</summary>
    [Test]
    public async Task Should_round_the_wall_past_its_width_and_hold_the_ledge_imprint()
    {
        const string name = "12342-round-wall-edge-r5-past-the-wall-refused.bodies.json.gz";
        var bytes = await File.ReadAllBytesAsync(Path.Combine(AppContext.BaseDirectory, "Reference", name));
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(bytes)))
            .IsEqualTo("752616FCD85ECE06E5E122EB0892D581E88F3F397171E1BF8ED6C76702340B48");
        using var compressed = new GZipStream(new MemoryStream(bytes), CompressionMode.Decompress);
        using var archive = await JsonDocument.ParseAsync(compressed);
        var input = BrepConverter.FromSolidCoreRecord(archive.RootElement.GetProperty("b1"));
        var snapshot = JsonSerializer.Serialize(input);
        var source = BrepConverter.ToKernel(input, validateTopology: true);
        await Assert.That(source.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        var sourceRecord = BrepConverter.ToRecordWithRadialUses(source);
        const double radius = 5;
        var wall = new BrepEdgeId(0);
        await Assert.That(source.GetEdge(wall).Curve.Evaluate(.5)).IsEqualTo(new Point3d(20, 20, -19));

        if (!BrepOperations.TryRoundSelectedEdges(input, [new(wall, radius)], out var portable, out var made))
            throw new InvalidOperationException("The native wall round must overflow to the retained inner crease.");

        portable.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(portable, validateTopology: true);
        await Assert.That(result.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(result.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(result.GetVolume(1e-8)).IsEqualTo(9296.076593955504).Within(1e-5);
        await Assert.That(made.Length).IsEqualTo(1);
        await Assert.That(result.GetFace(made[0]).SurfaceLabel is CylinderFaceLabel { Radius: radius }).IsTrue();

        await Assert.That(JsonSerializer.Serialize(portable.Edges[1] with { Uses = null }))
            .IsEqualTo(JsonSerializer.Serialize(sourceRecord.Edges[1] with { Uses = null }));
        var foot = new BrepEdgeId(14);
        var held = result.GetEdge(foot);
        await Assert.That(held.Interval).IsEqualTo(new ParameterInterval(0, .875));
        await Assert.That(held.Curve.Evaluate(.875)).IsEqualTo(new Point3d(20, 15, -40));
        var basis = sourceRecord.Edges[14].Curve as SegmentRecord ??
            throw new InvalidOperationException("The recorded foot needs its authored segment basis.");
        await Assert.That(portable.Edges[14].NativeCarrier is { Kind: NativeEdgeCarrierKind.BareLine } carrier &&
            carrier.BareLineBasis == basis).IsTrue();
        await Assert.That(result.TryBoundEdgeTrimGap(foot, 1e-8, out _)).IsTrue();
        await Assert.That(result.GetRadialEdgeUses(foot).Length).IsEqualTo(2);
        foreach (var occurrence in result.GetRadialEdgeUses(foot).ToArray())
        {
            var original = source.GetRadialEdgeUses(foot).ToArray().Single(use => use.Face == occurrence.Face);
            var oldFace = sourceRecord.Faces[original.Face.Index];
            var newFace = portable.Faces[occurrence.Face.Index];
            var oldTrim = sourceRecord.Loops[oldFace.Loops[original.LoopIndex]].Trims[original.TrimIndex];
            var newTrim = portable.Loops[newFace.Loops[occurrence.LoopIndex]].Trims[occurrence.TrimIndex];
            await Assert.That(newFace.Plane).IsEqualTo(oldFace.Plane);
            await Assert.That(JsonSerializer.Serialize(newTrim.ParameterCurve))
                .IsEqualTo(JsonSerializer.Serialize(oldTrim.ParameterCurve));
            await Assert.That((newTrim.ParameterInterval?.Start, newTrim.ParameterInterval?.End))
                .IsEqualTo(((double?)0, (double?).875));
        }

        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(snapshot);
    }
}
