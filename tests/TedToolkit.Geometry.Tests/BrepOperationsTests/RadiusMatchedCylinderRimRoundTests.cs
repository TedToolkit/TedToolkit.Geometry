// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class RadiusMatchedCylinderRimRoundTests
{
    private const string Archive = "5236-fillet-cylinder-end-with-its-own-radius.bodies.json.gz";
    private const string ArchiveSha = "D540C6D3A8DAED37C4842607E33327E22F364D5A30B839403FD41658A7A347E5";
    private static readonly BrepEdgeId UpperRim = new(2);

    /// <summary>Verifies that a round of the cylinder's own radius forms a hemisphere on its shortened wall.</summary>
    [Test]
    public async Task Should_replace_the_cylinder_cap_with_a_hemisphere_at_equal_radius()
    {
        var source = await ReadSource();
        var snapshot = JsonSerializer.Serialize(source);
        var stock = BrepConverter.ToKernel(source, validateTopology: true);
        await Assert.That(stock.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        var before = BrepConverter.ToRecordWithRadialUses(stock);

        var accepted = BrepOperations.TryRoundSelectedEdges(source, [new(UpperRim, 10)], out var record, out var made);
        await Assert.That(accepted).IsTrue();
        var moved = record!;
        moved.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(moved, validateTopology: true);
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((3, 4, 3));
        await Assert.That(made.Select(id => id.Index).SequenceEqual([1])).IsTrue();

        var volume = body.GetVolume(1e-8);
        var area = body.GetSurfaceArea(1e-7);
        await Assert.That(volume).IsEqualTo(8377.58040983022).Within(1e-4);
        await Assert.That(area).IsEqualTo(2199.1148575180723).Within(1e-4);
        await Assert.That(volume).IsEqualTo(Math.PI * (2_000 + 2_000d / 3)).Within(1e-4);
        await Assert.That(area).IsEqualTo(700 * Math.PI).Within(1e-4);
        await Assert.That(InRegion(body, new(9, 2, 21), exterior: false)).IsTrue();
        await Assert.That(InRegion(body, new(9, 2, 26), exterior: true)).IsTrue();
        await Assert.That(InRegion(body, new(1, 2, 28), exterior: false)).IsTrue();
        await Assert.That(InRegion(body, new(1, 2, 30.1), exterior: true)).IsTrue();

        await Assert.That(body.GetFace(new(1)).SurfaceLabel is SphereFaceLabel { Radius: 10 } sphere &&
            Near(sphere.Frame.Origin, new(0, 0, 20))).IsTrue();
        await Assert.That(Near(body.GetVertex(new(2)).Point, new(0, 0, 30))).IsTrue();
        await Assert.That(JsonSerializer.Serialize(moved.Faces[2])).IsEqualTo(JsonSerializer.Serialize(before.Faces[2]));
        await Assert.That(JsonSerializer.Serialize(moved.Edges[1])).IsEqualTo(JsonSerializer.Serialize(before.Edges[1]));
        await Assert.That(JsonSerializer.Serialize(moved.Vertices[0])).IsEqualTo(JsonSerializer.Serialize(before.Vertices[0]));
        await Assert.That(JsonSerializer.Serialize(moved.Loops[moved.Faces[2].Loops[0]]))
            .IsEqualTo(JsonSerializer.Serialize(before.Loops[before.Faces[2].Loops[0]]));
        await Assert.That(moved.Tolerance).IsEqualTo(before.Tolerance);
        await Assert.That(moved.Edges[0].Start).IsEqualTo(before.Edges[0].Start);
        await Assert.That(moved.Edges[0].End).IsEqualTo(20).Within(1e-9);
        var originalCarrier = before.Edges[0].NativeCarrier;
        var retainedCarrier = moved.Edges[0].NativeCarrier;
        await Assert.That(originalCarrier is { Kind: NativeEdgeCarrierKind.BareLine, BareLineBasis: not null }).IsTrue();
        await Assert.That(retainedCarrier is { Kind: NativeEdgeCarrierKind.BareLine, BareLineBasis: not null }).IsTrue();
        await Assert.That(retainedCarrier!.BareLineBasis).IsEqualTo(originalCarrier!.BareLineBasis);
        var shortenedSeam = body.GetEdge(new(0));
        var originalSeam = stock.GetEdge(new(0));
        foreach (var fraction in new[] { 0d, .25, .5, .75, 1d })
        {
            var station = shortenedSeam.Interval.Evaluate(fraction);
            await Assert.That(Near(shortenedSeam.Curve.Evaluate(station), originalSeam.Curve.Evaluate(station))).IsTrue();
        }
        await Assert.That((moved.Edges[2].Start, moved.Edges[2].End))
            .IsEqualTo((before.Edges[2].Start, before.Edges[2].End));
        await Assert.That(moved.Edges[2].CurveLabel is CircleRecord { Radius: 10 }).IsTrue();
        for (var i = 0; i < before.Edges.Length; i++)
            await Assert.That(moved.Edges[i].Uses.GetValueOrDefault().SequenceEqual(before.Edges[i].Uses.GetValueOrDefault())).IsTrue();
        for (var i = 0; i < body.Edges.Length; i++)
            await Assert.That(body.TryBoundEdgeTrimGap(new(i), 1e-7, out _)).IsTrue();

        var equator = body.GetEdge(UpperRim);
        var owners = body.GetRadialEdgeUses(UpperRim).ToArray();
        await Assert.That(owners.Length).IsEqualTo(2);
        foreach (var fraction in new[] { .12, .37, .68, .87 })
        {
            var parameter = equator.Interval.Evaluate(fraction);
            var support = body.TryGetEdgeUseFaceFrame(owners[0], parameter, new(owners[0].Face, false), out var a);
            var dome = body.TryGetEdgeUseFaceFrame(owners[1], parameter, new(owners[1].Face, false), out var b);
            await Assert.That(support && dome).IsTrue();
            await Assert.That(a.Normal.Direction.Dot(b.Normal.Direction)).IsGreaterThan(1 - 1e-10);
        }
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(snapshot);
    }

    /// <summary>Verifies the lower V end against the properly rotated upper-rim geometry and preserves the far cap.</summary>
    [Test]
    public async Task Should_round_the_lower_cylinder_end_on_its_original_chart()
    {
        var source = await ReadSource();
        var snapshot = JsonSerializer.Serialize(source);
        var stock = BrepConverter.ToKernel(source, validateTopology: true);
        var held = BrepConverter.ToRecordWithRadialUses(stock);
        BrepEdgeId lowerRim = new(1);
        var lowerOk = BrepOperations.TryRoundSelectedEdges(source, [new(lowerRim, 10)], out var lower, out var made);
        await Assert.That(lowerOk).IsTrue();
        await Assert.That(made.Single().Index).IsEqualTo(2);
        var record = lower!;
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((3, 4, 3));
        await Assert.That(body.GetFace(new(2)).SurfaceLabel is SphereFaceLabel { Radius: 10 } sphere &&
            Near(sphere.Frame.Origin, new(0, 0, 10))).IsTrue();
        await Assert.That(Near(body.GetVertex(new(2)).Point, default)).IsTrue();

        // A half-turn about X through mid-height brings the original native upper
        // configuration to the same physical end, with its wall still using V Max.
        var turnedFrame = Frame3d.TryCreate(new(0, 0, 30), new(1, 0, 0), new(0, -1, 0), out var frame);
        await Assert.That(turnedFrame).IsTrue();
        var rotated = BrepConverter.ToRecordWithRadialUses(stock.Transform(Transform3d.FromFrame(frame)));
        var mirroredOk = BrepOperations.TryRoundSelectedEdges(rotated, [new(UpperRim, 10)], out var mirrored, out _);
        await Assert.That(mirroredOk).IsTrue();
        var other = BrepConverter.ToKernel(mirrored!, validateTopology: true);
        await Assert.That(other.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        var volume = body.GetVolume(1e-8);
        var area = body.GetSurfaceArea(1e-7);
        await Assert.That(volume).IsEqualTo(8377.58040983022).Within(1e-4);
        await Assert.That(area).IsEqualTo(2199.1148575180723).Within(1e-4);
        await Assert.That(volume).IsEqualTo(other.GetVolume(1e-8)).Within(1e-4);
        await Assert.That(area).IsEqualTo(other.GetSurfaceArea(1e-7)).Within(1e-4);
        (Point3d Site, bool Exterior)[] samples =
            [(new(9, 2, 9), false), (new(9, 2, 4), true), (new(1, 2, 2), false), (new(1, 2, -.1), true)];
        foreach (var (site, exterior) in samples)
        {
            await Assert.That(InRegion(body, site, exterior)).IsTrue();
            await Assert.That(InRegion(other, site, exterior)).IsTrue();
        }

        await Assert.That(JsonSerializer.Serialize(record.Faces[1])).IsEqualTo(JsonSerializer.Serialize(held.Faces[1]));
        await Assert.That(JsonSerializer.Serialize(record.Edges[2])).IsEqualTo(JsonSerializer.Serialize(held.Edges[2]));
        await Assert.That(JsonSerializer.Serialize(record.Vertices[1])).IsEqualTo(JsonSerializer.Serialize(held.Vertices[1]));
        await Assert.That(JsonSerializer.Serialize(record.Loops[record.Faces[1].Loops[0]]))
            .IsEqualTo(JsonSerializer.Serialize(held.Loops[held.Faces[1].Loops[0]]));
        await Assert.That(record.Edges[0].Start).IsEqualTo(10).Within(1e-9);
        await Assert.That(record.Edges[0].End).IsEqualTo(held.Edges[0].End);
        await Assert.That(record.Edges[0].NativeCarrier!.BareLineBasis).IsEqualTo(held.Edges[0].NativeCarrier!.BareLineBasis);
        await Assert.That((record.Edges[1].Start, record.Edges[1].End)).IsEqualTo((held.Edges[1].Start, held.Edges[1].End));
        for (var i = 0; i < held.Edges.Length; i++)
            await Assert.That(record.Edges[i].Uses.GetValueOrDefault().SequenceEqual(held.Edges[i].Uses.GetValueOrDefault())).IsTrue();

        var trims = record.Loops[record.Faces[2].Loops[0]].Trims;
        await Assert.That(trims[0] is { Edge: 1, IsReversed: true }).IsTrue();
        await Assert.That(trims[2] is { Edge: null, SingularVertex: 2, IsReversed: false }).IsTrue();
        var meridian = body.GetEdge(new(3));
        await Assert.That(meridian.StartVertex?.Index).IsEqualTo(2);
        await Assert.That(meridian.EndVertex?.Index).IsEqualTo(0);
        for (var i = 0; i < body.Edges.Length; i++)
            await Assert.That(body.TryBoundEdgeTrimGap(new(i), 1e-7, out _)).IsTrue();
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(snapshot);
    }

    /// <summary>Replays #5236 at the smaller radius reported to retain a planar cap.</summary>
    [Test]
    public async Task Should_keep_the_tiny_end_cap_for_a_round_just_smaller_than_the_cylinder()
    {
        const double radius = 9.99;
        const double stockRadius = 10;
        const double height = 30;
        const double capRadius = stockRadius - radius;
        const double station = height - radius;
        var source = await ReadSource();
        var snapshot = JsonSerializer.Serialize(source);
        var stock = BrepConverter.ToKernel(source, validateTopology: true);
        var before = BrepConverter.ToRecordWithRadialUses(stock);

        await Assert.That(BrepOperations.TryRoundSelectedEdges(source, [new(UpperRim, radius)], out var result, out var made)).IsTrue();
        var record = result!;
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((4, 5, 3));

        var label = body.GetFace(made.Single()).SurfaceLabel as TorusFaceLabel;
        await Assert.That(label).IsNotNull();
        await Assert.That(label!.MajorRadius).IsEqualTo(capRadius).Within(1e-8);
        await Assert.That(label!.MinorRadius).IsEqualTo(radius).Within(1e-8);
        await Assert.That(Near(label!.Frame.Origin, new(0, 0, station))).IsTrue();

        var cap = body.GetFace(new(1));
        await Assert.That(cap.Plane).IsNotNull();
        var capRail = body.GetEdge(body.GetFaceEdgeIds(new(1)).Single());
        foreach (var fraction in new[] { .125, .375, .625, .875 })
        {
            var point = capRail.Curve.Evaluate(capRail.Interval.Evaluate(fraction));
            await Assert.That(point.Z).IsEqualTo(height).Within(1e-8);
            await Assert.That(double.Hypot(point.X, point.Y)).IsEqualTo(capRadius).Within(1e-8);
        }

        // Integrate the section with radial extent a + sqrt(r² - z²), z from 0 to r.
        var volume = Math.PI * (stockRadius * stockRadius * station + capRadius * capRadius * radius +
            Math.PI * capRadius * radius * radius / 2 + 2 * radius * radius * radius / 3);
        var area = Math.PI * (stockRadius * stockRadius + capRadius * capRadius + 2 * stockRadius * station +
            2 * radius * (Math.PI * capRadius / 2 + radius));
        await Assert.That(body.GetVolume(1e-8)).IsEqualTo(volume).Within(1e-4);
        await Assert.That(body.GetSurfaceArea(1e-7)).IsEqualTo(area).Within(1e-4);
        await Assert.That(InRegion(body, new(9, 2, 21), exterior: false)).IsTrue();
        await Assert.That(InRegion(body, new(9, 2, 26), exterior: true)).IsTrue();
        await Assert.That(JsonSerializer.Serialize(record.Faces[2])).IsEqualTo(JsonSerializer.Serialize(before.Faces[2]));
        await Assert.That(JsonSerializer.Serialize(record.Edges[1])).IsEqualTo(JsonSerializer.Serialize(before.Edges[1]));
        await Assert.That(record.Edges[0].NativeCarrier!.BareLineBasis).IsEqualTo(before.Edges[0].NativeCarrier!.BareLineBasis);
        await Assert.That(record.Edges[0].End).IsEqualTo(station).Within(1e-8);
        for (var i = 0; i < body.Edges.Length; i++)
            await Assert.That(body.TryBoundEdgeTrimGap(new(i), 1e-7, out _)).IsTrue();
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(snapshot);
    }

    /// <summary>Verifies atomic refusal when the requested radius exceeds the cylindrical radius.</summary>
    [Test]
    public async Task Should_refuse_a_round_larger_than_the_cylinder_radius()
    {
        var source = await ReadSource();
        var snapshot = JsonSerializer.Serialize(source);
        var accepted = BrepOperations.TryRoundSelectedEdges(source, [new(UpperRim, 10.01)], out var result, out var made);
        await Assert.That(accepted).IsFalse();
        await Assert.That(result).IsNull();
        await Assert.That(made.IsEmpty).IsTrue();
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(snapshot);
    }

    private static async Task<BrepRecord> ReadSource()
    {
        var bytes = await File.ReadAllBytesAsync(Path.Combine(AppContext.BaseDirectory, "Reference", Archive));
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(bytes))).IsEqualTo(ArchiveSha);
        using var memory = new MemoryStream(bytes);
        using var gzip = new GZipStream(memory, CompressionMode.Decompress);
        using var json = await JsonDocument.ParseAsync(gzip);
        var source = BrepConverter.FromSolidCoreRecord(json.RootElement.GetProperty("b2"));
        source.ValidateTopology(requireMatchingTrimParameters: true);
        return source;
    }

    private static bool InRegion(Brep body, Point3d point, bool exterior) =>
        body.ClassifyPoint(point, includeBoundary: false).Region is { } id &&
        body.GetRegion(id).IsExterior == exterior && (exterior || !body.GetRegion(id).IsVoid);

    private static bool Near(Point3d first, Point3d last) =>
        first.TryGetDistance(last, out var distance) && distance.Value + distance.ErrorBound <= 1e-8;
}
