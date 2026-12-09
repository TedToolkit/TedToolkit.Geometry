// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class SplitCoplanarShoulderTests
{
    /// <summary>Verifies that the native coplanar shoulder cut separates the boss in either tool orientation.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_split_the_native_coplanar_shoulder_in_tool_normal_order(bool reverse)
    {
        var source = await ReadNativeStock();
        var fingerprint = JsonSerializer.Serialize(source);
        var original = BrepConverter.ToKernel(source, validateTopology: true);
        await Assert.That(original.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();

        var (plane, window) = ReadTool(reverse);
        var blockVolume = 6.5 * 50 * 52.7 - 52.7 * (1 - Math.PI / 4);
        const double bossVolume = 3434;
        var direct = original.SplitBody((PlanarSurface3d)SurfaceConverter.ToKernel(plane), window);
        await Assert.That(direct.HasValue).IsTrue();
        await AssertCertifiedPart(direct!.Value.Negative, reverse ? bossVolume : blockVolume);
        await AssertCertifiedPart(direct.Value.Positive, reverse ? blockVolume : bossVolume);

        var parts = BrepOperations.SplitBody(source, plane, window);
        await Assert.That(parts.HasValue).IsTrue();
        var (negative, positive) = parts!.Value;
        var (block, boss) = reverse ? (positive, negative) : (negative, positive);
        block.ValidateTopology(requireMatchingTrimParameters: true);
        boss.ValidateTopology(requireMatchingTrimParameters: true);
        var behind = BrepConverter.ToKernel(block, validateTopology: true);
        var ahead = BrepConverter.ToKernel(boss, validateTopology: true);
        await Assert.That(behind.CheckBrep(BrepValidationLevel.Full).IsValid && ahead.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(behind.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(ahead.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((behind.Faces.Length, behind.Edges.Length, behind.Vertices.Length)).IsEqualTo((8, 19, 13));
        await Assert.That((ahead.Faces.Length, ahead.Edges.Length, ahead.Vertices.Length)).IsEqualTo((6, 12, 8));
        await Assert.That(behind.GetVolume(1e-9)).IsEqualTo(blockVolume).Within(1e-7);
        await Assert.That(ahead.GetVolume(1e-9)).IsEqualTo(bossVolume).Within(1e-7);

        var blockSite = new Point3d(-6, 10, 0);
        var bossSite = new Point3d(0, 40, 15);
        var newCap = new Point3d(-3.5, 40, 15);
        await Assert.That(HasMaterial(behind, blockSite) && HasMaterial(ahead, bossSite)).IsTrue();
        await Assert.That(HasMaterial(behind, bossSite) || HasMaterial(ahead, blockSite)).IsFalse();
        await Assert.That(HasMaterial(original, newCap)).IsTrue();
        await Assert.That(behind.ClassifyPoint(newCap).Location).IsEqualTo(BrepPointLocation.Face);
        await Assert.That(ahead.ClassifyPoint(newCap).Location).IsEqualTo(BrepPointLocation.Face);
        await Assert.That(ExteriorCapNormalX(behind, newCap)).IsEqualTo(1d).Within(1e-12);
        await Assert.That(ExteriorCapNormalX(ahead, newCap)).IsEqualTo(-1d).Within(1e-12);

        var shared = source.Edges.Single(edge =>
        {
            var start = source.Vertices[edge.StartVertex!.Value].Point;
            var end = source.Vertices[edge.EndVertex!.Value].Point;
            return start.X == 5 && end.X == -10 && start.Y == 50 && end.Y == 50 && Math.Abs(start.Z - 27.7) < 1e-12 &&
                Math.Abs(end.Z - 27.7) < 1e-12;
        });
        var shaft = JsonSerializer.Serialize(shared.Curve);
        var backSpan = block.Edges.Single(edge => JsonSerializer.Serialize(edge.Curve) == shaft);
        var frontSpan = boss.Edges.Single(edge => JsonSerializer.Serialize(edge.Curve) == shaft);
        await Assert.That(frontSpan.Start).IsEqualTo(shared.Start);
        await Assert.That(frontSpan.End).IsEqualTo(backSpan.Start);
        await Assert.That(backSpan.Start).IsEqualTo(1).Within(2e-15);
        await Assert.That(backSpan.End).IsEqualTo(shared.End);
        await Assert.That((backSpan.IsRayTraversalReversed, frontSpan.IsRayTraversalReversed))
            .IsEqualTo((shared.IsRayTraversalReversed, shared.IsRayTraversalReversed));
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(fingerprint);
    }

    /// <summary>Verifies that a nick is incomplete and a true miss returns the original records.</summary>
    [Test]
    public async Task Should_keep_partial_tool_and_miss_semantics()
    {
        var source = await ReadNativeStock();
        var (plane, window) = ReadTool(reverse: false);
        await Assert.That(BrepOperations.SplitBody(source, plane, new(30, 0, 40, 40)).HasValue).IsFalse();
        var miss = BrepOperations.SplitBody(source, plane with { Origin = new(-20, 0, -25) }, window);
        await Assert.That(miss.HasValue).IsTrue();
        await Assert.That(ReferenceEquals(miss!.Value.Negative, source) && ReferenceEquals(miss.Value.Positive, source)).IsTrue();
    }

    private static (PlaneSurfaceRecord Plane, Bounds2d Window) ReadTool(bool reverse)
    {
        var origin = new Coordinate3(-3.5, 0, -25);
        var u = new Coordinate3(0, 1, 0);
        var v = new Coordinate3(0, 0, 1);
        const double uMin = -86.19516468516993, vMin = -86.33016468516993;
        const double uMax = 136.1951646851699, vMax = 139.03016468516992;
        return reverse ? (new(origin, v, u), new(vMin, uMin, vMax, uMax)) : (new(origin, u, v), new(uMin, vMin, uMax, vMax));
    }

    private static async Task AssertCertifiedPart(Brep body, double exactVolume)
    {
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        var check = body.CheckOutwardSolid();
        await Assert.That(check.Status).IsEqualTo(BrepSolidCheckStatus.Outward);
        await Assert.That(check.Volume.HasValue).IsTrue();
        var enclosure = check.Volume!.Value;
        await Assert.That(enclosure.Sign).IsEqualTo(BrepVolumeSign.Positive);
        await Assert.That(enclosure.Lower).IsLessThanOrEqualTo(exactVolume);
        await Assert.That(enclosure.Upper).IsGreaterThanOrEqualTo(exactVolume);
    }

    private static bool HasMaterial(Brep body, Point3d point) => body.ClassifyPoint(point).Region is { } region &&
        !body.GetRegion(region).IsVoid;

    private static double ExteriorCapNormalX(Brep body, Point3d point)
    {
        if (body.ClassifyPoint(point).Boundary?.Face is not { } face)
            return double.NaN;
        var region = body.Regions.ToArray().Single(item => item.IsExterior);
        var use = region.Shells.ToArray().SelectMany(shell => body.GetShell(shell).Faces.ToArray()).Single(item => item.Face == face);
        return body.TryGetFaceNormalAtPoint(use, point, body.Tolerance, out var normal) ? normal.Direction.X : double.NaN;
    }

    private static async Task<BrepRecord> ReadNativeStock()
    {
        const string name = "3447-split-along-plane-of-a-face.bodies.json.gz";
        var bytes = await File.ReadAllBytesAsync(Path.Combine(AppContext.BaseDirectory, "Reference", name));
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(bytes)))
            .IsEqualTo("130298FD3A125710ECD7521FDD3F06615F9A27E7BBA532D13C84AB9E907E1167");
        using var compressed = new GZipStream(new MemoryStream(bytes), CompressionMode.Decompress);
        using var archive = await JsonDocument.ParseAsync(compressed);
        var source = BrepConverter.FromSolidCoreRecord(archive.RootElement.GetProperty("b17"));
        source.ValidateTopology(requireMatchingTrimParameters: true);
        return source;
    }
}
