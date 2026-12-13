// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the pinned shell/cov-shell-pocket-whose-floor-falls-to-a-drain case.

using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class NativeDrainPocketShellTests
{
    /// <summary>Builds the separated slab wall and pocket lining with the native drain split and exact history roles.</summary>
    [Test]
    public async Task Should_shell_a_four_facet_drain_pocket_and_keep_its_two_material_components()
    {
        var source = await ReadSource();
        var snapshot = JsonSerializer.Serialize(source);
        var original = BrepConverter.ToKernel(source, validateTopology: true);
        var opening = new BrepFaceId(0);
        var pick = new Point3d(13.333333333333332, 60, 50);
        await Assert.That(original.ClosestPointOnFace(opening, pick, 1e-7) is { Distance: <= 1e-7 }).IsTrue();

        var bounded = Enumerable.Range(0, original.Edges.Length).Select(i => new BrepEdgeId(i))
            .Where(id => original.GetEdge(id).Interval == new ParameterInterval(0, .75)).ToArray();
        await Assert.That(bounded.Length).IsEqualTo(4);
        foreach (var id in bounded)
        {
            var active = original.GetEdge(id).Interval;
            var uses = original.GetRadialEdgeUses(id).ToArray();
            await Assert.That(uses.Length).IsEqualTo(2);
            foreach (var use in uses)
            {
                var loop = original.GetLoop(original.GetFace(use.Face).Loops[use.LoopIndex]);
                var trim = loop.GetTrim(use.TrimIndex).ParameterCurve;
                await Assert.That(active.HasSameBounds(trim.DomainStart, trim.DomainEnd)).IsTrue();
            }
        }

        var portable = BrepOperations.Shell(source, -3, [opening]);

        portable.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(portable, validateTopology: true);
        var validation = result.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(validation.IsValid).IsTrue().Because(string.Join(" | ", validation.Findings));
        await Assert.That(result.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(result.GetMaterialCensus()).IsEqualTo((2, 0));
        await Assert.That((result.Faces.Length, result.Edges.Length, result.Vertices.Length)).IsEqualTo((28, 61, 39));
        await Assert.That(result.GetVolume(1e-8)).IsEqualTo(151815.7900294403).Within(2e-5);
        await Assert.That(result.GetSurfaceArea()).IsEqualTo(103622.1792133311).Within(2e-5);

        var wall = RequireRegion(new(10, 10, 1.5));
        var lining = RequireRegion(new(18, 45, 35));
        var exterior = RequireRegion(new(10, 45, 35));
        await Assert.That(wall == lining).IsFalse();
        await Assert.That(result.GetRegion(wall).IsVoid || result.GetRegion(lining).IsVoid).IsFalse();
        await Assert.That(RequireRegion(new(70, 45, 18))).IsEqualTo(lining);
        await Assert.That(RequireRegion(new(70, 45, 35))).IsEqualTo(exterior);
        await Assert.That(result.GetRegion(exterior).IsExterior).IsTrue();

        var first = new Point3d(70, 44.98324487323875, 16.476183529847248);
        var last = new Point3d(70, 45.01675512676125, 16.476183529847248);
        var split = Enumerable.Range(0, result.Edges.Length).Select(i => new BrepEdgeId(i)).Single(id =>
        {
            var edge = result.GetEdge(id);
            var a = result.GetVertex(edge.StartVertex!.Value).Point;
            var b = result.GetVertex(edge.EndVertex!.Value).Point;
            return Near(a, first) && Near(b, last) || Near(a, last) && Near(b, first);
        });

        var tracked = BrepOperations.ShellWithHistory(source, -3, [opening]);
        await Assert.That(JsonSerializer.Serialize(tracked.Body)).IsEqualTo(JsonSerializer.Serialize(portable));
        var history = tracked.History;
        history.ValidateCounts(new(portable.Faces.Length, portable.Edges.Length), [new(source.Faces.Length, source.Edges.Length)]);
        await Assert.That(history.Faces.Count(item => item.Change == BrepHistoryChange.Split &&
            item.Origins.SequenceEqual([BrepHistoryFaceOrigin.Face(0, opening.Index)]))).IsEqualTo(2);
        for (var index = 1; index < source.Faces.Length; index++)
        {
            await Assert.That(history.Faces.Count(item => item.Change == BrepHistoryChange.Kept &&
                item.Origins.SequenceEqual([BrepHistoryFaceOrigin.Face(0, index)]))).IsEqualTo(1);
            await Assert.That(history.Faces.Count(item => item.Change == BrepHistoryChange.Generated &&
                item.Origins.SequenceEqual([BrepHistoryFaceOrigin.Offset(0, index)]))).IsEqualTo(1);
        }
        await Assert.That(history.Edges.Count(edge => edge.Origins.IsEmpty)).IsEqualTo(5);
        await Assert.That(history.Edges[split.Index].Origins.IsEmpty).IsTrue();
        var splitFaces = history.Edges[split.Index].Faces.SelectMany(i => history.Faces[i].Origins).ToHashSet();
        await Assert.That(splitFaces.SetEquals([BrepHistoryFaceOrigin.Offset(0, 11), BrepHistoryFaceOrigin.Offset(0, 13)])).IsTrue();
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(snapshot);

        BrepRegionId RequireRegion(Point3d witness) => result.ClassifyPoint(witness).Region ??
            throw new InvalidOperationException($"The shell must resolve the region of {witness}.");

        static bool Near(Point3d a, Point3d b) => a.OffsetFrom(b).Length <= 1e-8;
    }

    /// <summary>Refuses to regenerate a pocket boundary that carries an unsupported face mass attribute.</summary>
    [Test]
    public async Task Should_refuse_to_rebuild_an_attributed_drain_pocket()
    {
        var source = await ReadSource();
        var face = source.Faces[10] with { MassAttribute = new MassAttributeRecord(1, .1) };
        var attributed = source with { Faces = source.Faces.SetItem(10, face) };
        await Assert.That(() => BrepOperations.Shell(attributed, -3, [new(0)])).Throws<NotSupportedException>();
    }

    /// <summary>Refuses to replace an authored floor support with the plane of its tolerant boundary.</summary>
    [Test]
    public async Task Should_refuse_to_rebuild_a_drain_pocket_with_a_displaced_authored_support()
    {
        const int floor = 5;
        const double displacement = 1e-6;
        var source = await ReadSource();
        var plane = (PlaneSurfaceRecord)source.Faces[floor].Plane!;
        var shifted = source with
        {
            Faces = source.Faces.SetItem(floor, source.Faces[floor] with
            {
                Plane = plane with { Origin = plane.Origin with { Z = plane.Origin.Z + displacement } },
            }),
        };
        shifted.ValidateTopology(requireMatchingTrimParameters: true);
        var snapshot = JsonSerializer.Serialize(shifted);
        var stock = BrepConverter.ToKernel(shifted, validateTopology: true);
        await Assert.That(stock.GetFace(new(floor)).Plane!.Origin.Z).IsEqualTo(displacement);
        await Assert.That(stock.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(stock.CheckOutwardSolid().IsOutward).IsTrue();

        await Assert.That(() => BrepOperations.Shell(shifted, -3, [new(0)])).Throws<NotSupportedException>();
        await Assert.That(() => BrepOperations.ShellWithHistory(shifted, -3, [new(0)])).Throws<NotSupportedException>();

        shifted.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(JsonSerializer.Serialize(shifted)).IsEqualTo(snapshot);
    }

    private static async Task<BrepRecord> ReadSource()
    {
        const string archive = "cov-shell-pocket-whose-floor-falls-to-a-drain.bodies.json.gz";
        var bytes = await File.ReadAllBytesAsync(Path.Combine(AppContext.BaseDirectory, "Reference", archive));
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(bytes)))
            .IsEqualTo("E69D996A5660A3CC9EE64726BFDF46954F43E53B99A19D34EE045DAD9590EE10");
        using var gzip = new GZipStream(new MemoryStream(bytes), CompressionMode.Decompress);
        using var json = await JsonDocument.ParseAsync(gzip);
        var body = BrepConverter.FromSolidCoreRecord(json.RootElement.GetProperty("b32"));
        body.ValidateTopology(requireMatchingTrimParameters: true);
        return body;
    }
}
