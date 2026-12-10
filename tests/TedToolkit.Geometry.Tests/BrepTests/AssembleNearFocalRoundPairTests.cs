// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.BrepTests;

internal sealed class AssembleNearFocalRoundPairTests
{
    /// <summary>Closes the archived near-focal pair through selected rounds while preserving the input record.</summary>
    [Test]
    public async Task Should_close_the_native_pair_with_sixteen_faces_and_the_measured_material_volume()
    {
        var bytes = await File.ReadAllBytesAsync(Path.Combine(AppContext.BaseDirectory, "Reference", "atomic_seed2_b27.bodies.json.gz"));
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(bytes)))
            .IsEqualTo("9FE37A98C25DC56A4BEEF9DA0952286526E8AE5645C3B547D7D0CC32682CF486");
        using var buffer = new MemoryStream(bytes, writable: false);
        using var compressed = new GZipStream(buffer, CompressionMode.Decompress);
        using var archive = await JsonDocument.ParseAsync(compressed);
        var input = BrepConverter.FromSolidCoreRecord(archive.RootElement.GetProperty("b27"));
        input.ValidateTopology(requireMatchingTrimParameters: true);
        var snapshot = JsonSerializer.Serialize(input);
        var source = BrepConverter.ToKernel(input, validateTopology: true);
        var floor = source.GetFace(new(9)).Plane!;
        var ok = BrepOperations.TryRoundSelectedEdges(input, [new(new(28), 2.99), new(new(22), 2.99)],
            out var portable, out var added);

        await Assert.That(ok).IsTrue();
        await Assert.That(added.Select(id => id.Index).SequenceEqual([12, 13, 14, 15])).IsTrue();
        portable!.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(portable!, validateTopology: true);
        await Assert.That((result.Faces.Length, result.Edges.Length, result.Vertices.Length)).IsEqualTo((16, 39, 25));
        await Assert.That(result.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(result.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(result.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(result.GetVolume(1e-8)).IsEqualTo(5550.953986400).Within(.005550953986400);
        await Assert.That(result.Faces.ToArray().Any(face => face.Plane is { } plane && plane.Origin == floor.Origin &&
            plane.AxisU == floor.AxisU && plane.AxisV == floor.AxisV)).IsTrue();
        await Assert.That(result.GetFace(added[2]).SurfaceLabel is TorusFaceLabel).IsTrue();
        await Assert.That(result.GetFace(added[3]).Plane).IsNotNull();
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(snapshot);
    }
}
