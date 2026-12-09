// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class ConsumedMitredBottomOpeningShellTests
{
    /// <summary>Verifies that the inward wall consumes the round and keeps the original bottom collar.</summary>
    [Test]
    public async Task Should_keep_the_old_collared_bottom_when_the_inset_consumes_its_round()
    {
        var source = await ReadNativeCase(coincident: false);
        var snapshot = JsonSerializer.Serialize(source);
        var original = BrepConverter.ToKernel(source, validateTopology: true);
        await Assert.That(original.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        var old = BrepConverter.ToRecordWithRadialUses(original);
        var portable = BrepOperations.Shell(source, -2, [new BrepFaceId(9)]);
        portable.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(portable, validateTopology: true);
        await Assert.That(result.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(result.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((result.Faces.Length, result.Edges.Length, result.Vertices.Length)).IsEqualTo((15, 32, 20));
        var stockVolume = original.GetVolume(1e-8);
        var volume = result.GetVolume(1e-8);
        const double sharpCavity = 36 * 26 * 8;
        var conservationReach = 2e-8 * (stockVolume + sharpCavity + volume);
        await Assert.That(volume).IsEqualTo(stockVolume - sharpCavity).Within(conservationReach);
        await Assert.That(volume).IsEqualTo(4445.694671392324).Within(2e-4);
        await Assert.That(result.GetSurfaceArea(1e-7)).IsEqualTo(4700.592894753861).Within(2e-4);

        var revised = BrepConverter.ToRecordWithRadialUses(result);
        var supports = revised.Faces.Select(Form).ToArray();
        var originalFaces = old.Faces.Select(face => Array.IndexOf(supports, Form(face))).ToArray();
        await Assert.That(originalFaces.All(id => id >= 0) && originalFaces.Distinct().Count() == 10).IsTrue();
        var collar = result.GetFace(new(originalFaces[9]));
        var loops = collar.Loops.ToArray().Select(id => result.GetLoop(id)).ToArray();
        await Assert.That(loops.Length).IsEqualTo(2);
        await Assert.That(loops.Count(loop => HasRim(loop, 1.5))).IsEqualTo(1);
        await Assert.That(loops.Count(loop => HasRim(loop, 2))).IsEqualTo(1);
        foreach (var edge in old.Edges)
        {
            var form = JsonSerializer.Serialize(edge.Curve);
            var owners = edge.Uses.GetValueOrDefault().Select(use => originalFaces[use.Face]).Order();
            var retained = revised.Edges.Count(other => other.Start == edge.Start && other.End == edge.End &&
                JsonSerializer.Serialize(other.Curve) == form && other.Uses.GetValueOrDefault().Select(use => use.Face).Order().SequenceEqual(owners));
            await Assert.That(retained).IsEqualTo(1);
        }

        await Assert.That(InRegion(result, new(1.75, 15, .1), exterior: false)).IsTrue();
        await Assert.That(InRegion(result, new(2.25, 15, .1), exterior: true)).IsTrue();
        await Assert.That(InRegion(result, new(20, 15, 7.8), exterior: true)).IsTrue();
        await Assert.That(InRegion(result, new(20, 15, 8.2), exterior: false)).IsTrue();
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(snapshot);

        bool HasRim(BrepLoop loop, double inset)
        {
            var corners = loop.Edges.ToArray().Select(use => result.GetEdge(use.Edge)).SelectMany(edge =>
                new[] { result.GetVertex(edge.StartVertex!.Value).Point, result.GetVertex(edge.EndVertex!.Value).Point }).Distinct().ToArray();
            return corners.Length == 4 && corners.All(point => Near(point.Z, 0) &&
                (Near(point.X, inset) || Near(point.X, 40 - inset)) && (Near(point.Y, inset) || Near(point.Y, 30 - inset)));
        }
    }

    /// <summary>Verifies that the exact radius match shares the four held opening rails and their sources without a collar.</summary>
    [Test]
    public async Task Should_reuse_the_complete_rim_when_the_inward_wall_equals_the_round_radius()
    {
        var source = await ReadNativeCase(coincident: true);
        var snapshot = JsonSerializer.Serialize(source);
        var stock = BrepConverter.ToKernel(source, validateTopology: true);
        await Assert.That(stock.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        var opening = new BrepFaceId(4);
        var pristine = BrepConverter.ToRecordWithRadialUses(stock);

        var portable = BrepOperations.Shell(source, -2, [opening]);
        portable.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(portable, validateTopology: true);
        var tracked = BrepOperations.ShellWithHistory(source, -2, [opening]);
        await Assert.That(JsonSerializer.Serialize(tracked.Body)).IsEqualTo(JsonSerializer.Serialize(portable));
        var history = tracked.History;
        history.ValidateCounts(new(body.Faces.Length, body.Edges.Length), [new(source.Faces.Length, source.Edges.Length)]);
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((14, 28, 16));
        var stockVolume = stock.GetVolume(1e-8);
        var volume = body.GetVolume(1e-8);
        var conservationReach = 2e-8 * (stockVolume + 7488 + volume);
        await Assert.That(volume).IsEqualTo(stockVolume - 7488).Within(conservationReach);
        await Assert.That(volume).IsEqualTo(4394.890822681632).Within(2e-4);
        await Assert.That(body.GetSurfaceArea(1e-7)).IsEqualTo(4669.557489053123).Within(2e-4);

        var revised = BrepConverter.ToRecordWithRadialUses(body);
        var forms = revised.Faces.Select(Form).ToArray();
        var originalFaces = pristine.Faces.Select(face => Array.IndexOf(forms, Form(face))).ToArray();
        await Assert.That(originalFaces[opening.Index]).IsEqualTo(-1);
        await Assert.That(originalFaces.Where(i => i >= 0).Distinct().Count()).IsEqualTo(9);
        await Assert.That(history.Faces.Count(face => face.Change == BrepHistoryChange.Kept)).IsEqualTo(9);
        await Assert.That(history.Faces.Count(face => face.Change == BrepHistoryChange.Generated)).IsEqualTo(5);
        for (var i = 0; i < originalFaces.Length; i++)
            if (originalFaces[i] >= 0)
                await Assert.That(history.Faces[originalFaces[i]].Origins.SequenceEqual([BrepHistoryFaceOrigin.Face(0, i)])).IsTrue();

        (int Axis, double Level, int Source)[] supports = [(0, 2, 8), (0, 38, 6), (1, 2, 7), (1, 28, 5), (2, 8, 9)];
        foreach (var (axis, level, original) in supports)
        {
            var origin = BrepHistoryFaceOrigin.Offset(0, original);
            var face = Enumerable.Range(0, body.Faces.Length).Single(i => history.Faces[i].Origins.SequenceEqual([origin]));
            await Assert.That(body.GetFace(new(face)).Surface.ControlPoints.ToArray()
                .All(point => Near(Coordinate(point, axis), level))).IsTrue();
        }

        var oldRim = stock.GetFaceEdgeIds(opening).ToHashSet();
        var retainedEdges = new HashSet<int>();
        for (var i = 0; i < pristine.Edges.Length; i++)
        {
            var edge = pristine.Edges[i];
            var form = JsonSerializer.Serialize(edge.Curve);
            var target = Enumerable.Range(0, revised.Edges.Length).Where(j => revised.Edges[j].Start == edge.Start &&
                revised.Edges[j].End == edge.End && JsonSerializer.Serialize(revised.Edges[j].Curve) == form).ToArray();
            await Assert.That(target.Length).IsEqualTo(1);
            retainedEdges.Add(target[0]);
            await Assert.That(history.Edges[target[0]].Origins.SequenceEqual([new BrepHistoryEdgeOrigin.Edge(0, i)])).IsTrue();
            var oldOwners = edge.Uses.GetValueOrDefault().Where(use => use.Face != opening.Index)
                .Select(use => originalFaces[use.Face]).ToArray();
            var uses = body.GetRadialEdgeUses(new(target[0])).ToArray();
            await Assert.That(uses.Length).IsEqualTo(2);
            await Assert.That(oldOwners.All(owner => uses.Any(use => use.Face.Index == owner))).IsTrue();
            if (oldRim.Contains(new(i)))
            {
                var inset = uses.Single(use => !oldOwners.Contains(use.Face.Index)).Face;
                var patch = body.GetFace(inset).Surface;
                var site = patch.Evaluate((patch.DomainU.Start + patch.DomainU.End) / 2,
                    (patch.DomainV.Start + patch.DomainV.End) / 2);
                await Assert.That(Near(site.X, 2) || Near(site.X, 38) || Near(site.Y, 2) || Near(site.Y, 28)).IsTrue();
                await Assert.That(body.TryBoundEdgeTrimGap(new(target[0]), 1e-5, out _)).IsTrue();
            }
        }
        await Assert.That(InRegion(body, new(1.9, 15, .1), exterior: false)).IsTrue();
        await Assert.That(InRegion(body, new(2.1, 15, .1), exterior: true)).IsTrue();
        await Assert.That(InRegion(body, new(20, 15, 8.2), exterior: false)).IsTrue();
        await Assert.That(history.Edges.Count(edge => edge.Origins.Length == 1)).IsEqualTo(28);
        var generatedSources = Enumerable.Range(0, body.Edges.Length).Where(i => !retainedEdges.Contains(i))
            .Select(i => history.Edges[i].Origins.Single()).ToHashSet();
        await Assert.That(generatedSources.SetEquals(Enumerable.Range(12, 8).Select(i => new BrepHistoryEdgeOrigin.Edge(0, i))))
            .IsTrue();
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(snapshot);

        static double Coordinate(Point3d point, int axis) => axis switch { 0 => point.X, 1 => point.Y, _ => point.Z };
    }

    /// <summary>Verifies old collar and rim origins, actual inset support copies, and the source-free opening cut.</summary>
    [Test]
    public async Task Should_trace_the_consumed_round_shell_without_assigning_sources_to_new_aperture_edges()
    {
        var source = await ReadNativeCase(coincident: false);
        var before = JsonSerializer.Serialize(source);
        var opening = new BrepFaceId(9);
        var original = BrepOperations.Shell(source, -2, [opening]);
        var tracked = BrepOperations.ShellWithHistory(source, -2, [opening]);
        tracked.Body.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(JsonSerializer.Serialize(tracked.Body)).IsEqualTo(JsonSerializer.Serialize(original));
        var body = BrepConverter.ToKernel(tracked.Body, validateTopology: true);
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        var history = tracked.History;
        history.ValidateCounts(new(body.Faces.Length, body.Edges.Length), [new(source.Faces.Length, source.Edges.Length)]);
        var kept = history.Faces.Where(face => face.Change == BrepHistoryChange.Kept).ToArray();
        var allSourceFaces = Enumerable.Range(0, source.Faces.Length).Select(i => BrepHistoryFaceOrigin.Face(0, i));
        await Assert.That(kept.Select(face => face.Origins.Single()).Order().SequenceEqual(allSourceFaces)).IsTrue();
        await Assert.That(history.Faces.Count(face => face.Change == BrepHistoryChange.Generated)).IsEqualTo(5);

        (int Axis, double Level, int Source)[] supports = [(0, 2, 4), (0, 38, 7), (1, 2, 8), (1, 28, 6), (2, 8, 5)];
        foreach (var (axis, level, old) in supports)
        {
            var origin = BrepHistoryFaceOrigin.Offset(0, old);
            var match = Enumerable.Range(0, body.Faces.Length).Single(i =>
                history.Faces[i].Change == BrepHistoryChange.Generated && history.Faces[i].Origins.SequenceEqual([origin]));
            await Assert.That(body.GetFace(new(match)).Surface.ControlPoints.ToArray()
                .All(point => Near(Coordinate(point, axis), level))).IsTrue();
        }

        var collar = new BrepFaceId(Enumerable.Range(0, body.Faces.Length).Single(i =>
            history.Faces[i].Origins.SequenceEqual([BrepHistoryFaceOrigin.Face(0, opening.Index)])));
        var rim = body.GetFaceEdgeIds(collar);
        await Assert.That(rim.Length).IsEqualTo(8);
        (int Axis, double Outer, double Inner, int Source)[] sides =
            [(0, 38.5, 38, 2), (1, 28.5, 28, 5), (0, 1.5, 2, 8), (1, 1.5, 2, 11)];
        foreach (var (axis, outer, inner, old) in sides)
        {
            var retained = rim.Single(id => AtLevel(id, axis, outer));
            var cut = rim.Single(id => AtLevel(id, axis, inner));
            await Assert.That(history.Edges[retained.Index].Origins.SequenceEqual([new BrepHistoryEdgeOrigin.Edge(0, old)])).IsTrue();
            await Assert.That(history.Edges[cut.Index].Origins.IsEmpty).IsTrue();
        }
        var edges = Enumerable.Range(0, body.Edges.Length).Select(i => new BrepEdgeId(i)).ToArray();
        var post = edges.Single(id => AtLevel(id, 0, 2) && AtLevel(id, 1, 2));
        var roof = edges.Single(id => AtLevel(id, 0, 2) && AtLevel(id, 2, 8));
        await Assert.That(history.Edges[post.Index].Origins.SequenceEqual([new BrepHistoryEdgeOrigin.Edge(0, 12)])).IsTrue();
        await Assert.That(history.Edges[roof.Index].Origins.SequenceEqual([new BrepHistoryEdgeOrigin.Edge(0, 13)])).IsTrue();
        await Assert.That(history.Edges.Count(edge => edge.Origins.IsEmpty)).IsEqualTo(4);
        await Assert.That(history.Edges.Count(edge => edge.Origins.Length == 1)).IsEqualTo(28);
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(before);

        bool AtLevel(BrepEdgeId id, int axis, double level)
        {
            var edge = body.GetEdge(id);
            var a = edge.Curve.Evaluate(edge.Interval.Min);
            var b = edge.Curve.Evaluate(edge.Interval.Max);
            return Near(Coordinate(a, axis), level) && Near(Coordinate(b, axis), level);
        }

        static double Coordinate(Point3d point, int axis) => axis switch { 0 => point.X, 1 => point.Y, _ => point.Z };
    }

    private static async Task<BrepRecord> ReadNativeCase(bool coincident)
    {
        var archive = coincident
            ? "316-shell-open-beside-a-bottom-round-r2-as-large-as-the-wall-steps.bodies.json.gz"
            : "316-shell-open-beside-a-bottom-round-smaller-than-the-wall.bodies.json.gz";
        var bytes = await File.ReadAllBytesAsync(Path.Combine(AppContext.BaseDirectory, "Reference", archive));
        var expected = coincident ? "A7516573E712CF36225EFB8B39316E6556D3FD2A605FEB52A4B200D8519C5333"
            : "6EB7E7D0EE4982B65B2F5515E780E71776CA7E5371E0B187074A519FC3C06260";
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(bytes))).IsEqualTo(expected);
        using var zip = new GZipStream(new MemoryStream(bytes), CompressionMode.Decompress);
        using var document = await JsonDocument.ParseAsync(zip);
        var source = BrepConverter.FromSolidCoreRecord(document.RootElement.GetProperty("b7"));
        source.ValidateTopology(requireMatchingTrimParameters: true);
        return source;
    }

    private static bool Near(double a, double b) => Math.Abs(a - b) <= 1e-7;

    private static string Form(FaceRecord face) => JsonSerializer.Serialize(face with { Loops = [], FirstSideIsReversed = false });

    private static bool InRegion(Brep body, Point3d point, bool exterior) =>
        body.ClassifyPoint(point, includeBoundary: false).Region is { } id && body.GetRegion(id).IsExterior == exterior &&
        (exterior || !body.GetRegion(id).IsVoid);
}
