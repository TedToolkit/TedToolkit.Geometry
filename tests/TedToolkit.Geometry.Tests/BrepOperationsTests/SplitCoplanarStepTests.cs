// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class SplitCoplanarStepTests
{
    private const string Archive = "4654-split-body-by-its-own-face-extended.bodies.json.gz";
    private const double Station = 15;

    /// <summary>Splits the native step prism on the extended shoulder plane in either tool orientation.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_split_the_native_step_prism_and_retain_source_edge_clocks(bool reverse)
    {
        var source = await ReadStock();
        var fingerprint = JsonSerializer.Serialize(source);
        var (plane, window) = ReadTool(reverse);
        var parts = BrepOperations.SplitBody(source, plane, window);
        await Assert.That(parts.HasValue).IsTrue();
        var (negative, positive) = parts!.Value;
        var (columnRecord, toeRecord) = reverse ? (positive, negative) : (negative, positive);
        var column = await ReadPart(columnRecord, 9000);
        var toe = await ReadPart(toeRecord, 5000);

        var columnSite = new Point3d(7.5, 10, 20);
        var toeSite = new Point3d(27.5, 10, 5);
        var cutSite = new Point3d(Station, 10, 5);
        var shoulderSite = new Point3d(Station, 10, 20);
        await Assert.That(HasMaterial(column, columnSite) && HasMaterial(toe, toeSite)).IsTrue();
        await Assert.That(HasMaterial(column, toeSite) || HasMaterial(toe, columnSite) || HasMaterial(toe, shoulderSite)).IsFalse();
        await Assert.That(column.ClassifyPoint(cutSite).Location).IsEqualTo(BrepPointLocation.Face);
        await Assert.That(toe.ClassifyPoint(cutSite).Location).IsEqualTo(BrepPointLocation.Face);
        var shoulder = column.ClassifyPoint(shoulderSite);
        await Assert.That(shoulder.Location).IsEqualTo(BrepPointLocation.Face);
        await Assert.That(shoulder.Boundary!.Value.Face).IsEqualTo(column.ClassifyPoint(cutSite).Boundary!.Value.Face);

        var native = source.Edges.Where(edge => edge.NativeCarrier is not null).ToArray();
        await Assert.That(native.Length).IsEqualTo(4);
        foreach (var edge in native)
        {
            var first = Point(source, edge.StartVertex);
            var last = Point(source, edge.EndVertex);
            var owner = Math.Min(first.X, last.X) < Station ? columnRecord : toeRecord;
            var held = FindEdge(owner, first, last);
            await Assert.That((held.Start, held.End)).IsEqualTo((edge.Start, edge.End));
            await Assert.That(JsonSerializer.Serialize(held.NativeCarrier)).IsEqualTo(JsonSerializer.Serialize(edge.NativeCarrier));
            await Assert.That(JsonSerializer.Serialize(held.Curve)).IsEqualTo(JsonSerializer.Serialize(edge.Curve));
        }

        var clipped = source.Edges.Where(edge =>
            (Point(source, edge.StartVertex).X - Station) * (Point(source, edge.EndVertex).X - Station) < 0).ToArray();
        await Assert.That(clipped.Length).IsEqualTo(2);
        foreach (var edge in clipped)
        {
            var first = Point(source, edge.StartVertex);
            var last = Point(source, edge.EndVertex);
            var station = first with { X = Station };
            var firstOwner = first.X < Station ? columnRecord : toeRecord;
            var secondOwner = first.X < Station ? toeRecord : columnRecord;
            var firstPiece = FindEdge(firstOwner, first, station);
            var secondPiece = FindEdge(secondOwner, station, last);
            var time = (Station - first.X) / (last.X - first.X);
            await Assert.That((firstPiece.Start, firstPiece.End, secondPiece.Start, secondPiece.End))
                .IsEqualTo((edge.Start, time, time, edge.End));
        }
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(fingerprint);
    }

    /// <summary>Retains finite-tool limits and refuses source metadata the Boolean route cannot preserve.</summary>
    [Test]
    public async Task Should_keep_a_nick_a_miss_and_an_attributed_source_distinct()
    {
        var source = await ReadStock();
        var (plane, window) = ReadTool(reverse: false);
        await Assert.That(BrepOperations.SplitBody(source, plane, new(5, -11, 15, -3)).HasValue).IsFalse();
        var miss = BrepOperations.SplitBody(source, plane with { Origin = new(60, 0, 10) }, window);
        await Assert.That(miss.HasValue).IsTrue();
        await Assert.That(ReferenceEquals(miss!.Value.Negative, source) && ReferenceEquals(miss.Value.Positive, source)).IsTrue();

        var vertex = source.Vertices[0] with { MassAttribute = new(1, .1) };
        var attributed = source with { Vertices = source.Vertices.SetItem(0, vertex) };
        await Assert.That(BrepConverter.ToKernel(attributed, validateTopology: true).CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(BrepOperations.SplitBody(attributed, plane, window).HasValue).IsFalse();
    }

    private static async Task<Brep> ReadPart(BrepRecord record, double expectedVolume)
    {
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var part = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(part.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(part.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((part.Faces.Length, part.Edges.Length, part.Vertices.Length)).IsEqualTo((6, 12, 8));
        var check = part.CheckOutwardSolid();
        await Assert.That(check.Status).IsEqualTo(BrepSolidCheckStatus.Outward);
        await Assert.That(check.Volume.HasValue).IsTrue();
        await Assert.That(check.Volume!.Value.Lower).IsLessThanOrEqualTo(expectedVolume);
        await Assert.That(check.Volume!.Value.Upper).IsGreaterThanOrEqualTo(expectedVolume);
        await Assert.That(part.GetVolume(1e-9)).IsEqualTo(expectedVolume).Within(1e-7);
        return part;
    }

    private static EdgeRecord FindEdge(BrepRecord record, Coordinate3 first, Coordinate3 last) =>
        record.Edges.Single(edge => Point(record, edge.StartVertex) == first && Point(record, edge.EndVertex) == last);

    private static Coordinate3 Point(BrepRecord record, int? vertex) => record.Vertices[vertex!.Value].Point;

    private static bool HasMaterial(Brep body, Point3d point) => body.ClassifyPoint(point).Region is { } region &&
        !body.GetRegion(region).IsVoid;

    private static (PlaneSurfaceRecord Plane, Bounds2d Window) ReadTool(bool reverse)
    {
        var origin = new Coordinate3(Station, 0, 10);
        var u = new Coordinate3(0, 1, 0);
        var v = new Coordinate3(0, 0, 1);
        const double uMin = -62.33681287847954, vMin = -72.83681287847955;
        const double uMax = 82.33681287847955, vMax = 82.83681287847955;
        return reverse ? (new(origin, v, u), new(vMin, uMin, vMax, uMax)) : (new(origin, u, v), new(uMin, vMin, uMax, vMax));
    }

    private static async Task<BrepRecord> ReadStock()
    {
        var bytes = await File.ReadAllBytesAsync(Path.Combine(AppContext.BaseDirectory, "Reference", Archive));
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(bytes)))
            .IsEqualTo("C0CDBAED9DFFDF79423E71A12DF21CDCFCA93864743AE4C106FF5EEE3517D72D");
        using var compressed = new GZipStream(new MemoryStream(bytes), CompressionMode.Decompress);
        using var archive = await JsonDocument.ParseAsync(compressed);
        var source = BrepConverter.FromSolidCoreRecord(archive.RootElement.GetProperty("b12"));
        source.ValidateTopology(requireMatchingTrimParameters: true);
        return source;
    }
}
