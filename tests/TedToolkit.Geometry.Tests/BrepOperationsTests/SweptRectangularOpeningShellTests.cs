// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class SweptRectangularOpeningShellTests
{
    /// <summary>Verifies an open, constant-wall shell through the complete three-span native bent bar.</summary>
    [Test]
    public async Task Should_keep_the_held_outer_sweep_and_open_the_inset_at_the_start_cap()
    {
        var source = await ReadNativeSweptBar();
        var snapshot = JsonSerializer.Serialize(source);
        var stock = BrepConverter.ToKernel(source, validateTopology: true);
        await Assert.That(stock.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That((stock.Faces.Length, stock.Edges.Length, stock.Vertices.Length)).IsEqualTo((14, 28, 16));
        var old = BrepConverter.ToRecordWithRadialUses(stock);

        var portable = BrepOperations.Shell(source, -.5, [new BrepFaceId(0)]);
        portable.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(portable, validateTopology: true);
        await Assert.That(result.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(result.IsManifoldSolid).IsTrue();
        await Assert.That(result.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((result.Faces.Length, result.Edges.Length, result.Vertices.Length)).IsEqualTo((27, 56, 32));
        var volume = result.GetVolume(1e-8);
        var actualStock = stock.GetVolume(1e-8);
        var exactCavity = 28 * (59.5 + 15 * Math.PI);
        var conservationTolerance = 2e-8 * (Math.Abs(actualStock) + exactCavity + Math.Abs(volume));
        await Assert.That(volume).IsEqualTo(actualStock - exactCavity).Within(conservationTolerance);
        await Assert.That(volume).IsEqualTo(1299.4823364296562).Within(.01);
        await Assert.That(result.GetSurfaceArea(1e-7)).IsEqualTo(5210.932400533613).Within(.03);

        var now = BrepConverter.ToRecordWithRadialUses(result);
        var newForms = now.Faces.Select(Support).ToArray();
        var owners = old.Faces.Select(face => Array.IndexOf(newForms, Support(face))).ToArray();
        await Assert.That(owners.All(index => index >= 0) && owners.Distinct().Count() == old.Faces.Length).IsTrue();
        foreach (var oldEdge in old.Edges)
        {
            var curve = JsonSerializer.Serialize(oldEdge.Curve);
            var same = now.Edges.Where(edge => edge.Start == oldEdge.Start && edge.End == oldEdge.End &&
                JsonSerializer.Serialize(edge.Curve) == curve).ToArray();
            await Assert.That(same.Length).IsEqualTo(1);
            var actual = same[0].Uses.GetValueOrDefault().Select(use => use.Face).Order().ToArray();
            var expected = oldEdge.Uses.GetValueOrDefault().Select(use => owners[use.Face]).Order().ToArray();
            await Assert.That(actual.SequenceEqual(expected)).IsTrue();
        }

        var q = Math.Sqrt(.5);
        Point3d Bend(double radius) => new(30 - radius * q, .3, -30 - radius * q);
        await Assert.That(InMaterial(result, new(3.75, .3, -10))).IsTrue();
        await Assert.That(InExterior(result, new(3.25, .3, -10))).IsTrue();
        await Assert.That(InMaterial(result, Bend(33.75))).IsTrue();
        await Assert.That(InExterior(result, Bend(33.25))).IsTrue();
        await Assert.That(InMaterial(result, Bend(26.25))).IsTrue();
        await Assert.That(InExterior(result, Bend(26.75))).IsTrue();
        await Assert.That(InMaterial(result, new(59.75, .3, -60))).IsTrue();
        await Assert.That(InExterior(result, new(59.25, .3, -60))).IsTrue();
        await Assert.That(InExterior(result, new(.3, .2, -.1))).IsTrue();
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(snapshot);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(stock))).IsEqualTo(JsonSerializer.Serialize(old));
    }

    /// <summary>Verifies that the generated swept inset and new opening rim have their individual operand sources.</summary>
    [Test]
    public async Task Should_trace_each_inset_band_and_the_new_rim_to_their_own_held_sources()
    {
        var source = await ReadNativeSweptBar();
        var snapshot = JsonSerializer.Serialize(source);
        var normal = BrepOperations.Shell(source, -.5, [new BrepFaceId(0)]);
        var tracked = BrepOperations.ShellWithHistory(source, -.5, [new BrepFaceId(0)]);
        tracked.Body.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(JsonSerializer.Serialize(tracked.Body)).IsEqualTo(JsonSerializer.Serialize(normal));
        var body = BrepConverter.ToKernel(tracked.Body, validateTopology: true);
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        var history = tracked.History;
        history.ValidateCounts(new(body.Faces.Length, body.Edges.Length), [new(source.Faces.Length, source.Edges.Length)]);
        var kept = history.Faces.Where(face => face.Change == BrepHistoryChange.Kept).ToArray();
        await Assert.That(kept.Select(face => face.Origins.Single())
            .Order().SequenceEqual(Enumerable.Range(0, source.Faces.Length).Select(i => BrepHistoryFaceOrigin.Face(0, i)))).IsTrue();

        // These interior witnesses distinguish both transverse sides, the inner and
        // outer bend, both straight spans and the offset far cap independently of face order.
        var q = Math.Sqrt(.5);
        (int Source, Point3d Point)[] expected =
        [
            (7, new(-3.5, 0, -15)), (13, new(3.5, 0, -15)), (8, new(0, -2, -15)), (11, new(0, 2, -15)),
            (5, Bend(33.5, 0)), (12, Bend(26.5, 0)), (6, Bend(30, -2)), (10, Bend(30, 2)),
            (2, new(44.75, 0, -56.5)), (3, new(44.75, 0, -63.5)), (4, new(44.75, -2, -60)), (9, new(44.75, 2, -60)),
            (1, new(59.5, 0, -60)),
        ];
        await Assert.That(history.Faces.Count(face => face.Change == BrepHistoryChange.Generated)).IsEqualTo(expected.Length);
        foreach (var (original, point) in expected)
        {
            var origin = BrepHistoryFaceOrigin.Offset(0, original);
            var matches = Enumerable.Range(0, body.Faces.Length)
                .Where(i => history.Faces[i].Origins.SequenceEqual([origin])).ToArray();
            await Assert.That(matches.Length).IsEqualTo(1);
            var surface = body.GetFace(new(matches[0])).Surface;
            var at = surface.Evaluate((surface.DomainU.Start + surface.DomainU.End) / 2,
                (surface.DomainV.Start + surface.DomainV.End) / 2);
            await Assert.That(double.Hypot(double.Hypot(point.X - at.X, point.Y - at.Y), point.Z - at.Z)).IsLessThan(1e-7);
        }

        var collar = Enumerable.Range(0, body.Faces.Length).Single(i =>
            history.Faces[i].Origins.SequenceEqual([BrepHistoryFaceOrigin.Face(0, 0)]));
        var openings = body.GetFaceEdgeIds(new(collar));
        await Assert.That(openings.Length).IsEqualTo(8);
        (bool X, double Coordinate, int Source)[] rims = [(true, -3.5, 0), (false, -2, 1), (true, 3.5, 2), (false, 2, 3)];
        foreach (var (x, coordinate, original) in rims)
        {
            var match = openings.Single(id =>
            {
                var edge = body.GetEdge(id);
                var a = edge.Curve.Evaluate(edge.Interval.Min);
                var b = edge.Curve.Evaluate(edge.Interval.Max);
                return Near(x ? a.X : a.Y, coordinate) && Near(x ? b.X : b.Y, coordinate);
            });
            await Assert.That(history.Edges[match.Index].Origins.SequenceEqual([new BrepHistoryEdgeOrigin.Edge(0, original)])).IsTrue();
        }
        var edgeOrigins = history.Edges.Select(edge => edge.Origins.Single()).OfType<BrepHistoryEdgeOrigin.Edge>().ToArray();
        await Assert.That(edgeOrigins.Length).IsEqualTo(body.Edges.Length);
        await Assert.That(Enumerable.Range(0, source.Edges.Length).All(i =>
            edgeOrigins.Count(origin => origin.OperandIndex == 0 && origin.EdgeIndex == i) == 2)).IsTrue();
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(snapshot);

        Point3d Bend(double radius, double y) => new(30 - radius * q, y, -30 - radius * q);
        static bool Near(double value, double expected) => Math.Abs(value - expected) <= 1e-7;
    }

    private static async Task<BrepRecord> ReadNativeSweptBar()
    {
        const string name = "566-shell-swept-bar-with-bend.bodies.json.gz";
        var bytes = await File.ReadAllBytesAsync(Path.Combine(AppContext.BaseDirectory, "Reference", name));
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(bytes)))
            .IsEqualTo("B34C3504A5FB71087CDA25EA69EDD69F5C44D299CBAD3504CB17E724D34624A1");
        using var gzip = new GZipStream(new MemoryStream(bytes), CompressionMode.Decompress);
        using var archive = await JsonDocument.ParseAsync(gzip);
        var source = BrepConverter.FromSolidCoreRecord(archive.RootElement.GetProperty("b2"));
        source.ValidateTopology(requireMatchingTrimParameters: true);
        return source;
    }

    private static string Support(FaceRecord face) =>
        JsonSerializer.Serialize(face with { Loops = [], FirstSideIsReversed = false });

    private static bool InMaterial(Brep body, Point3d point) =>
        body.ClassifyPoint(point, includeBoundary: false).Region is { } region &&
        body.GetRegion(region) is { IsExterior: false, IsVoid: false };

    private static bool InExterior(Brep body, Point3d point) =>
        body.ClassifyPoint(point, includeBoundary: false).Region is { } region && body.GetRegion(region).IsExterior;
}
