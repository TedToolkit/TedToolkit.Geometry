// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors

using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class RevolvedVaseShellTests
{
    /// <summary>Shells the archived #4567 vase inward and keeps the six authored exterior charts and their radial edges.</summary>
    [Test]
    public async Task Should_shell_a_regular_revolved_meridian_between_its_pole_and_mouth()
    {
        var path = Path.Combine(AppContext.BaseDirectory, "Reference", "4567-shell-spline-revolved-vase.bodies.json.gz");
        var bytes = await File.ReadAllBytesAsync(path);
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(bytes)))
            .IsEqualTo("CCAA89D5141B725A3E64E5826A97E45D43F313E6ABD35A297BC6B7F5F9702EF5");
        using var compressed = new GZipStream(new MemoryStream(bytes), CompressionMode.Decompress);
        using var archive = await JsonDocument.ParseAsync(compressed);
        var stock = BrepConverter.FromSolidCoreRecord(archive.RootElement.GetProperty("b2"));
        var original = BrepConverter.ToKernel(stock, validateTopology: true);
        await Assert.That(original.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        var canonical = BrepConverter.ToRecordWithRadialUses(original);
        var snapshot = JsonSerializer.Serialize(stock);

        var result = BrepOperations.Shell(stock, -2, [new(6)]);
        result.ValidateTopology(requireMatchingTrimParameters: true);
        var shell = BrepConverter.ToKernel(result, validateTopology: true);
        await Assert.That(shell.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(shell.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(shell.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((shell.Faces.Length, shell.Edges.Length, shell.Vertices.Length)).IsEqualTo((13, 24, 14));

        // Independently integrating the signed regular meridian offset gives V=11609.122926056283 and A=11681.1178102043.
        var volume = shell.GetVolume(1e-8);
        var area = shell.GetSurfaceArea(1e-8);
        await Assert.That(shell.TryGetVolumeEnclosure(out var certified)).IsTrue();
        await Assert.That(certified.Lower).IsGreaterThan(0).And.IsLessThanOrEqualTo(volume);
        await Assert.That(certified.Upper).IsGreaterThanOrEqualTo(volume);
        await Assert.That(volume).IsEqualTo(11609.122935440337).Within(.002);
        await Assert.That(area).IsEqualTo(11681.117810059151).Within(.003);
        var annulus = shell.GetFace(new(6));
        await Assert.That(annulus.Loops.Length).IsEqualTo(2);
        await Assert.That(annulus.Plane!.Origin).IsEqualTo(original.GetFace(new(6)).Plane!.Origin);
        var insideRim = shell.GetLoop(annulus.Loops[1]).GetTrim(0).Edge!.Value;
        var orbit = shell.GetEdge(insideRim);
        foreach (var fraction in new[] { 0d, .125, .5, .875 })
        {
            var point = orbit.Curve.Evaluate(orbit.Interval.Evaluate(fraction));
            await Assert.That(point.Y).IsEqualTo(46).Within(1e-9);
            await Assert.That(double.Hypot(point.X, point.Z)).IsEqualTo(3.969530254527716).Within(5e-5);
        }
        var pole = shell.Vertices.ToArray().Single(vertex => vertex.Point.Y > 1 && vertex.Point.Y < 2.1 && vertex.Point.X == 0 &&
            vertex.Point.Z == 0);
        await Assert.That(pole.Point.Y).IsEqualTo(2.003349018176773).Within(5e-5);
        for (var i = 0; i < original.Edges.Length; i++)
            await Assert.That(JsonSerializer.Serialize(result.Edges[i] with { Uses = null }))
                .IsEqualTo(JsonSerializer.Serialize(canonical.Edges[i] with { Uses = null }));
        for (var i = 0; i < 6; i++)
            await Assert.That(JsonSerializer.Serialize(result.Faces[i]))
                .IsEqualTo(JsonSerializer.Serialize(canonical.Faces[i]));
        await Assert.That(JsonSerializer.Serialize(stock)).IsEqualTo(snapshot);
    }
}
