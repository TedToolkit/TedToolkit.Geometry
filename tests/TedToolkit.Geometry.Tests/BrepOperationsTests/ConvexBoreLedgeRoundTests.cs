// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class ConvexBoreLedgeRoundTests
{
    /// <summary>Rounds the archived axial guide, preserves the tangent bore seam and leaves the front round selection attached to its new rib.</summary>
    [Test]
    public async Task Should_round_the_convex_ledge_and_keep_the_unselected_tangent_seam()
    {
        var input = await ReadStock();
        var snapshot = JsonSerializer.Serialize(input);
        var source = BrepConverter.ToKernel(input, validateTopology: true);
        var guide = Pick(source, new(12, 25.5, 33));
        var seam = Pick(source, new(12, 39, 33));
        var remainder = Pick(source, new(15, 30, 33));

        var accepted = BrepOperations.TryRoundSelectedEdges(input, [new(guide, .5)], out var output, out var faces);

        await Assert.That(accepted).IsTrue();
        await Assert.That(faces.Length).IsEqualTo(1);
        var portable = output!;
        portable.ValidateTopology(requireMatchingTrimParameters: true);
        var rounded = BrepConverter.ToKernel(portable, validateTopology: true);
        await Assert.That(rounded.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(rounded.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That((rounded.Faces.Length, rounded.Edges.Length, rounded.Vertices.Length)).IsEqualTo((27, 74, 49));
        await Assert.That(rounded.GetVolume(1e-9)).IsEqualTo(43913.50449121959).Within(4.4e-7);
        var cylinder = (CylinderFaceLabel)rounded.GetFace(faces[0]).SurfaceLabel!;
        await Assert.That(cylinder.Radius).IsEqualTo(.5);
        await Assert.That(cylinder.Frame.Origin.OffsetFrom(new(Math.Sqrt(156), 30, 32.5)).Length).IsLessThan(1e-8);

        var before = source.GetEdge(seam);
        var after = rounded.GetEdge(seam);
        await Assert.That(after.Interval).IsEqualTo(before.Interval);
        await Assert.That(after.Tolerance).IsEqualTo(before.Tolerance);
        await Assert.That(after.StartVertex).IsEqualTo(before.StartVertex);
        await Assert.That(after.EndVertex).IsEqualTo(before.EndVertex);
        await Assert.That(rounded.GetRadialEdgeUses(seam).SequenceEqual(source.GetRadialEdgeUses(seam))).IsTrue();
        foreach (var t in new[] { before.Interval.Min, before.Interval.Midpoint, before.Interval.Max })
        {
            await Assert.That(after.Curve.Evaluate(t)).IsEqualTo(before.Curve.Evaluate(t));
            foreach (var use in source.GetRadialEdgeUses(seam).ToArray())
                await Assert.That(ReadTrim(rounded, use).Evaluate(t)).IsEqualTo(ReadTrim(source, use).Evaluate(t));
        }

        var edge = rounded.GetEdge(remainder);
        await Assert.That(edge.Interval.Min).IsGreaterThan(source.GetEdge(remainder).Interval.Min);
        await Assert.That(edge.Interval.Max).IsEqualTo(source.GetEdge(remainder).Interval.Max);
        var first = edge.StartVertex!.Value;
        await Assert.That(rounded.GetVertex(first).Point.OffsetFrom(new(Math.Sqrt(156), 30, 33)).Length).IsLessThan(1e-8);
        var rib = rounded.GetFaceEdgeIds(faces[0]).Single(id => id != guide && rounded.GetEdge(id).StartVertex == first);
        await Assert.That(rounded.TryBoundEdgeTrimGap(rib, 5e-7, out _)).IsTrue();
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(snapshot);
    }

    /// <summary>Refuses a convex round larger than the held axial guide without returning a partially edited body.</summary>
    [Test]
    public async Task Should_keep_the_source_when_the_radius_cannot_fit_the_held_ends()
    {
        var input = await ReadStock();
        var source = BrepConverter.ToKernel(input, validateTopology: true);
        var guide = Pick(source, new(12, 25.5, 33));
        var original = JsonSerializer.Serialize(input);

        var accepted = BrepOperations.TryRoundSelectedEdges(input, [new(guide, 20)], out var output, out var faces);

        await Assert.That(accepted).IsFalse();
        await Assert.That(output is null).IsTrue();
        await Assert.That(faces.IsEmpty).IsTrue();
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(original);
    }

    private static BrepEdgeId Pick(Brep stock, Point3d point) => Enumerable.Range(0, stock.Edges.Length)
        .Select(i => new BrepEdgeId(i)).Single(id => stock.ClosestPointOnEdge(id, point) is { Distance: <= 1e-8, EdgeParameter: { } t } &&
            stock.GetEdge(id).Interval is var range && range.Min < t && t < range.Max);

    private static ICurve3d ReadTrim(Brep body, BrepEdgeUseReference use) =>
        body.GetLoop(body.GetFace(use.Face).Loops[use.LoopIndex]).GetTrim(use.TrimIndex).ParameterCurve;

    private static async Task<BrepRecord> ReadStock()
    {
        const string fixture = "10876-fillet-ledge-convex-and-concave-edges-at-bore-r0-5.bodies.json.gz";
        var bytes = await File.ReadAllBytesAsync(Path.Combine(AppContext.BaseDirectory, "Reference", fixture));
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(bytes)))
            .IsEqualTo("A82574E69D507AAB95154C943B8E692FF6CAEC8AFA8C5214EF774C6B078E93B5");
        using var gzip = new GZipStream(new MemoryStream(bytes), CompressionMode.Decompress);
        using var json = await JsonDocument.ParseAsync(gzip);
        return BrepConverter.FromSolidCoreRecord(json.RootElement.GetProperty("b255"));
    }
}
