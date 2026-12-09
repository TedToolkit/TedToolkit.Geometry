// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the saved planar b4 operand in SolidCore gallery case #3633.

using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class NativeClosedSquarePyramidWriterTests
{
    /// <summary>Writes a centered square pyramid without changing its authored plane charts and boundary clocks.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_round_trip_the_native_square_pyramid(bool placed)
    {
        var raw = ReadPyramid();
        var stock = BrepConverter.FromSolidCoreRecord(raw);
        var placement = placed ? new Transform3d(new(7, -11, 13), new(0, 1, 0), new(0, 0, 1)) : Transform3d.Identity;
        if (placed)
            stock = BrepConverter.ToRecordWithRadialUses(BrepConverter.ToKernel(stock, validateTopology: true).Transform(placement));
        var before = JsonSerializer.Serialize(stock);
        var bytes = BrepConverter.ToSolidCoreNative(stock, preserveBoundaries: placed).Encode();
        var file = SolidCoreNativeBrepFile.Decode(bytes);
        var restored = BrepConverter.FromSolidCoreNative(file);
        restored.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(restored, validateTopology: true);
        var report = body.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(report.IsValid).IsTrue().Because(string.Join(" | ", report.Findings));
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((5, 8, 5));
        await Assert.That(body.GetVolume(1e-8)).IsEqualTo(4000d / 3).Within(1e-7);
        await Assert.That(body.GetSurfaceArea(1e-8)).IsEqualTo(400 + 400 * Math.Sqrt(2)).Within(1e-7);
        await Assert.That(body.ClassifyPoint(placement.Transform(new Point3d(-6, 2, 3)), includeBoundary: false).Region)
            .IsEqualTo(new BrepRegionId(1));
        await Assert.That(body.ClassifyPoint(placement.Transform(new Point3d(-6, 7, .5)), includeBoundary: false).Region)
            .IsEqualTo(new BrepRegionId(0));

        await Assert.That(file.Solid.GetProperty("version").GetInt32()).IsEqualTo(5);
        await Assert.That(file.Metadata.GetProperty("preserve_boundaries").GetBoolean()).IsEqualTo(placed);
        await Assert.That(bytes.SequenceEqual(BrepConverter.ToSolidCoreNative(restored, preserveBoundaries: placed).Encode())).IsTrue();
        if (!placed)
            foreach (var field in new[] { "tolerance", "regions", "shells", "vertices", "faces", "edges" })
                await Assert.That(JsonElement.DeepEquals(raw.GetProperty(field), file.Solid.GetProperty(field))).IsTrue().Because(field);

        var shell = restored.Shells.Single();
        var exterior = restored.Regions[0].Shells.Single();
        var material = restored.Regions[1].Shells.Single();
        await Assert.That(shell.Faces.Length).IsEqualTo(5);
        await Assert.That((exterior.Shell, material.Shell)).IsEqualTo((0, 0));
        await Assert.That(exterior.IsReversed != material.IsReversed).IsTrue();
        await Assert.That(restored.Faces.Select(face => restored.Loops[face.Loops.Single()].Trims.Length).Order()
            .SequenceEqual([3, 3, 3, 3, 4])).IsTrue();
        for (var i = 0; i < restored.Edges.Length; i++)
        {
            var edge = restored.Edges[i];
            var uses = edge.Uses!.Value;
            await Assert.That((edge.Start, edge.End, uses.Length)).IsEqualTo((0d, 1d, 2));
            await Assert.That(edge.Curve is SegmentRecord && edge.CurveLabel is null).IsTrue();
            await Assert.That(uses[0].Face != uses[1].Face && uses[0].IsUpper != uses[1].IsUpper).IsTrue();
            await Assert.That(body.TryBoundEdgeTrimGap(new(i), 1e-8, out _)).IsTrue();
        }
        await Assert.That(JsonSerializer.Serialize(stock)).IsEqualTo(before);
    }

    /// <summary>Refuses a rectangular base on an otherwise valid pyramid with square-compatible plane charts.</summary>
    [Test]
    public async Task Should_refuse_a_rectangular_base_with_the_same_pyramid_topology()
    {
        var record = BrepConverter.FromSolidCoreRecord(ReadPyramid());
        var stretch = new Transform3d(default, new(1, 0, 0), new(0, 1.25, 0), new(0, 0, 1));
        var pyramid = BrepConverter.ToKernel(record, validateTopology: true).Transform(stretch);
        var report = pyramid.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(report.IsValid).IsTrue().Because(string.Join(" | ", report.Findings));
        await Assert.That((pyramid.Faces.Length, pyramid.Edges.Length, pyramid.Vertices.Length)).IsEqualTo((5, 8, 5));
        await Assert.That(pyramid.GetVolume(1e-8)).IsEqualTo(5000d / 3).Within(1e-7);
        var rectangular = BrepConverter.ToRecordWithRadialUses(pyramid);
        await Assert.That(() => BrepConverter.ToSolidCoreNative(rectangular)).Throws<NotSupportedException>()
            .WithMessageMatching("*square base with a centered apex*");
    }

    private static JsonElement ReadPyramid()
    {
        const string name = "3633-sphere-intersect-pyramid-apex-at-centre.bodies.json.gz";
        const string hash = "F81E9767B9B0334AF505EC736E87579F5120ACED6C2AC186BC66CF11C32420C1";
        using var input = File.OpenRead(Path.Combine(AppContext.BaseDirectory, "Reference", name));
        if (System.Convert.ToHexString(SHA256.HashData(input)) != hash)
            throw new InvalidDataException($"The saved native pyramid fixture '{name}' differs from the pin.");
        input.Position = 0;
        using var archive = new GZipStream(input, CompressionMode.Decompress);
        using var document = JsonDocument.Parse(archive);
        return document.RootElement.GetProperty("b4").Clone();
    }
}
