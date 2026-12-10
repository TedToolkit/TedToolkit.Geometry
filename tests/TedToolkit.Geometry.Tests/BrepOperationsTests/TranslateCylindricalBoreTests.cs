// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts transform_face_translates_a_bore_without_resizing_it in solidcore-ops/src/offset/tests.rs.

using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class TranslateCylindricalBoreTests
{
    /// <summary>Moves the native R2 bore sideways while retaining the source radius, cap stations, trims and history.</summary>
    [Test]
    [Arguments(0d)]
    [Arguments(17d)]
    public async Task Should_move_the_bore_axis_and_keep_the_original_boundary_clocks(double axial)
    {
        var (stock, source, wall) = ReadStock();
        var input = JsonSerializer.Serialize(stock);
        var moved = BrepOperations.TranslateCylindricalBoreWithHistory(stock, wall, new(1, 0, axial));
        moved.Body.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(moved.Body, validateTopology: true);
        await Assert.That(JsonSerializer.Serialize(stock)).IsEqualTo(input);
        await Assert.That(result.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(result.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That((result.Faces.Length, result.Edges.Length, result.Vertices.Length)).IsEqualTo((7, 15, 10));
        await Assert.That(result.GetVolume(1e-9)).IsEqualTo(6000 - 40 * Math.PI).Within(1e-7);
        var cylinder = (CylinderFaceLabel)result.GetFace(wall).SurfaceLabel!;
        var sourceCylinder = (CylinderFaceLabel)source.GetFace(wall).SurfaceLabel!;
        await Assert.That(cylinder.Radius).IsEqualTo(2d);
        await Assert.That(cylinder.Frame.Origin).IsEqualTo(sourceCylinder.Frame.Origin.Along(new(1, 0, 0), 1));
        await Assert.That(cylinder.Frame.ZAxis).IsEqualTo(sourceCylinder.Frame.ZAxis);
        await Assert.That(IsExterior(result, new(12.5, 10, 5))).IsTrue();
        await Assert.That(IsExterior(result, new(8.5, 10, 5))).IsFalse();

        var affected = source.GetFaceEdgeIds(wall).ToHashSet();
        await Assert.That(affected.Count).IsEqualTo(3);
        var vertices = new HashSet<BrepVertexId>();
        for (var i = 0; i < source.Edges.Length; i++)
        {
            var id = new BrepEdgeId(i);
            var edge = source.GetEdge(id);
            var translated = result.GetEdge(id);
            await Assert.That(translated.Interval).IsEqualTo(edge.Interval);
            await Assert.That(translated.Tolerance).IsEqualTo(edge.Tolerance);
            await Assert.That((translated.StartVertex, translated.EndVertex)).IsEqualTo((edge.StartVertex, edge.EndVertex));
            var uses = source.GetRadialEdgeUses(id).ToArray();
            await Assert.That(result.GetRadialEdgeUses(id).ToArray().SequenceEqual(uses)).IsTrue();
            var history = moved.History.Edges[i];
            await Assert.That(history.Origins.Single()).IsEqualTo(new BrepHistoryEdgeOrigin.Edge(0, i));
            await Assert.That(history.Faces.SequenceEqual(uses.Select(use => use.Face.Index).Distinct().Order())).IsTrue();
            if (!affected.Contains(id))
            {
                await Assert.That(translated.Curve.Evaluate(.5 * (edge.Interval.Min + edge.Interval.Max)))
                    .IsEqualTo(edge.Curve.Evaluate(.5 * (edge.Interval.Min + edge.Interval.Max)));
                continue;
            }

            vertices.Add(edge.StartVertex!.Value);
            vertices.Add(edge.EndVertex!.Value);
            await Assert.That(result.TryBoundEdgeTrimGap(id, source.Tolerance, out _)).IsTrue();
            foreach (var use in uses)
            {
                var faceUse = new BrepFaceUse(use.Face, false);
                var firstFace = source.GetFace(use.Face);
                var lastFace = result.GetFace(use.Face);
                var before = source.GetLoopTrim(faceUse, firstFace.Loops[use.LoopIndex], use.TrimIndex) with { IsReversed = false };
                var after = result.GetLoopTrim(faceUse, lastFace.Loops[use.LoopIndex], use.TrimIndex) with { IsReversed = false };
                await Assert.That((after.ParameterCurve.DomainStart, after.ParameterCurve.DomainEnd))
                    .IsEqualTo((before.ParameterCurve.DomainStart, before.ParameterCurve.DomainEnd));
                foreach (var fraction in new[] { 0d, .25, .5, .75, 1d })
                {
                    var start = source.EvaluateParameterTrim(before, fraction);
                    var end = result.EvaluateParameterTrim(after, fraction);
                    if (use.Face == wall)
                        await Assert.That(end).IsEqualTo(start);
                    var original = firstFace.Surface.Evaluate(start.X, start.Y);
                    var shifted = lastFace.Surface.Evaluate(end.X, end.Y);
                    await Assert.That(shifted.OffsetFrom(original.Along(new(1, 0, 0), 1)).Length).IsLessThanOrEqualTo(1e-10);
                }
            }
        }

        await Assert.That(vertices.Count).IsEqualTo(2);
        for (var i = 0; i < source.Vertices.Length; i++)
        {
            var id = new BrepVertexId(i);
            var before = source.GetVertex(id);
            var expected = vertices.Contains(id) ? before.Point.Along(new(1, 0, 0), 1) : before.Point;
            await Assert.That(result.GetVertex(id).Point).IsEqualTo(expected);
        }
        for (var i = 0; i < stock.Faces.Length; i++)
        {
            await Assert.That(moved.History.Faces[i].Origins.Single()).IsEqualTo(BrepHistoryFaceOrigin.Face(0, i));
            await Assert.That(moved.History.Faces[i].Change).IsEqualTo(i == wall.Index ? BrepHistoryChange.Modified : BrepHistoryChange.Kept);
            if (i != wall.Index)
                await Assert.That(moved.Body.Faces[i].Plane).IsEqualTo(stock.Faces[i].Plane);
        }
    }

    /// <summary>Translates the archived #4010 bore while retaining the non-unit rim clocks and the negative seam start.</summary>
    [Test]
    public async Task Should_translate_the_archived_bore_in_its_authored_clocks()
    {
        const string fixture = "4010-shell-open-at-through-hole-wall.bodies.json.gz";
        var bytes = await File.ReadAllBytesAsync(Path.Combine(AppContext.BaseDirectory, "Reference", fixture));
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(bytes)))
            .IsEqualTo("4CABC8750A9DA5C07F3B2B63A64A658EA573834C3CE48DED72367DC4E7E3BFEC");
        using var stream = new MemoryStream(bytes);
        using var gzip = new GZipStream(stream, CompressionMode.Decompress);
        using var archive = JsonDocument.Parse(gzip);
        var stock = BrepConverter.FromSolidCoreRecord(archive.RootElement.GetProperty("b2"));
        var saved = JsonSerializer.Serialize(stock);
        var source = BrepConverter.ToKernel(stock, validateTopology: true);
        var before = BrepConverter.ToRecordWithRadialUses(source);
        BrepFaceId wall = new(1);
        var moved = BrepOperations.TranslateCylindricalBoreWithHistory(stock, wall, new(1, 0, 0));
        moved.Body.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(moved.Body, validateTopology: true);
        await Assert.That(JsonSerializer.Serialize(stock)).IsEqualTo(saved);
        await Assert.That(result.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(result.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That((result.Faces.Length, result.Edges.Length, result.Vertices.Length)).IsEqualTo((7, 15, 10));
        await Assert.That(result.GetVolume(1e-9)).IsEqualTo((40 * 30 - 25 * Math.PI) * 12.5).Within(1e-6);
        var oldLabel = (CylinderFaceLabel)source.GetFace(wall).SurfaceLabel!;
        var label = (CylinderFaceLabel)result.GetFace(wall).SurfaceLabel!;
        var translatedCenter = oldLabel.Frame.Origin.Along(new(1, 0, 0), 1);
        await Assert.That(label.Frame.Origin.OffsetFrom(translatedCenter).Length).IsLessThanOrEqualTo(1e-12);
        await Assert.That(label.Frame.ZAxis).IsEqualTo(oldLabel.Frame.ZAxis);
        await Assert.That(label.Radius).IsEqualTo(5d);
        await Assert.That(result.GetEdge(new(4)).Interval).IsEqualTo(new ParameterInterval(0, 10 * Math.PI));
        await Assert.That(result.GetEdge(new(6)).Interval).IsEqualTo(new ParameterInterval(0, 10 * Math.PI));
        var seam = result.GetEdge(new(5)).Interval;
        await Assert.That(seam.Min).IsLessThan(0d);
        await Assert.That(seam.Max).IsEqualTo(12.5);

        for (var i = 0; i < source.Edges.Length; i++)
        {
            BrepEdgeId id = new(i);
            var original = source.GetEdge(id);
            var translated = result.GetEdge(id);
            await Assert.That(translated.Interval).IsEqualTo(original.Interval);
            await Assert.That(translated.Tolerance).IsEqualTo(original.Tolerance);
            var uses = source.GetRadialEdgeUses(id).ToArray();
            await Assert.That(result.GetRadialEdgeUses(id).ToArray().SequenceEqual(uses)).IsTrue();
            await Assert.That(moved.History.Edges[i].Origins.Single()).IsEqualTo(new BrepHistoryEdgeOrigin.Edge(0, i));
            await Assert.That(moved.History.Edges[i].Faces.SequenceEqual(uses.Select(use => use.Face.Index).Distinct().Order())).IsTrue();
            if (i is >= 4 and <= 6)
            {
                foreach (var use in uses)
                {
                    var oldTrim = source.GetLoop(source.GetFace(use.Face).Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
                    var newTrim = result.GetLoop(result.GetFace(use.Face).Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
                    await Assert.That((newTrim.ParameterCurve.DomainStart, newTrim.ParameterCurve.DomainEnd))
                        .IsEqualTo((oldTrim.ParameterCurve.DomainStart, oldTrim.ParameterCurve.DomainEnd));
                }
            }
            else
                await Assert.That(JsonSerializer.Serialize(moved.Body.Edges[i])).IsEqualTo(JsonSerializer.Serialize(before.Edges[i]));
        }
        for (var i = 0; i < before.Faces.Length; i++)
        {
            await Assert.That(moved.History.Faces[i].Origins.Single()).IsEqualTo(BrepHistoryFaceOrigin.Face(0, i));
            await Assert.That(moved.History.Faces[i].Change).IsEqualTo(i == wall.Index ? BrepHistoryChange.Modified : BrepHistoryChange.Kept);
            if (i == wall.Index)
                continue;
            var original = before.Faces[i];
            var held = moved.Body.Faces[i];
            await Assert.That(held.Plane).IsEqualTo(original.Plane);
            await Assert.That(held.ModeledDomain).IsEqualTo(original.ModeledDomain);
            await Assert.That(JsonSerializer.Serialize(moved.Body.Loops[held.Loops[0]]))
                .IsEqualTo(JsonSerializer.Serialize(before.Loops[original.Loops[0]]));
        }
    }

    /// <summary>Returns the original record and identity history when the displacement is axial.</summary>
    [Test]
    public async Task Should_keep_the_same_record_for_axial_displacement()
    {
        var (stock, _, wall) = ReadStock();
        var moved = BrepOperations.TranslateCylindricalBoreWithHistory(stock, wall, new(0, 0, -7));
        await Assert.That(ReferenceEquals(stock, moved.Body)).IsTrue();
        for (var i = 0; i < stock.Faces.Length; i++)
        {
            await Assert.That(moved.History.Faces[i].Origins.Single()).IsEqualTo(BrepHistoryFaceOrigin.Face(0, i));
            await Assert.That(moved.History.Faces[i].Change).IsEqualTo(BrepHistoryChange.Kept);
        }
        for (var i = 0; i < stock.Edges.Length; i++)
            await Assert.That(moved.History.Edges[i].Origins.Single()).IsEqualTo(new BrepHistoryEdgeOrigin.Edge(0, i));
    }

    /// <summary>Retains the resolved lateral component when large products nearly cancel on a tilted axis.</summary>
    [Test]
    public async Task Should_resolve_lateral_motion_on_a_tilted_axis_with_a_large_axial_component()
    {
        var offset = Brep.ResolveCylindricalBoreLateralOffset(new(.6, 0, .8), new(6e16, 1, 8e16));
        // The reference projects the exact values of the six stored binary doubles before rounding the result.
        await Assert.That(offset.X).IsEqualTo(3.552713678800501).Within(1e-14);
        await Assert.That(offset.Y).IsEqualTo(1d).Within(1e-14);
        await Assert.That(offset.Z).IsEqualTo(-2.664535259100376).Within(1e-14);
    }

    /// <summary>Rejects bores that meet an exterior wall and bores whose destination lies outside the prism.</summary>
    [Test]
    [Arguments(18d)]
    [Arguments(30d)]
    public async Task Should_refuse_a_bore_without_clearance(double shift)
    {
        var (stock, _, wall) = ReadStock();
        var before = JsonSerializer.Serialize(stock);
        await Assert.That(() => BrepOperations.TranslateCylindricalBore(stock, wall, new(shift, 0, 0)))
            .Throws<InvalidOperationException>();
        await Assert.That(JsonSerializer.Serialize(stock)).IsEqualTo(before);
    }

    /// <summary>Rejects a planar cap passed as the cylindrical wall.</summary>
    [Test]
    public async Task Should_refuse_a_selected_cap()
    {
        var (stock, source, _) = ReadStock();
        var cap = Enumerable.Range(0, source.Faces.Length).First(i => source.GetFace(new(i)).Loops.Length == 2);
        await Assert.That(() => BrepOperations.TranslateCylindricalBore(stock, new(cap), new(1, 0, 0)))
            .Throws<NotSupportedException>();
    }

    private static (BrepRecord Record, Brep Body, BrepFaceId Wall) ReadStock()
    {
        var outer = new PlanarProfileLoop([
            new ProfileLine(new(0, 0), new(30, 0)), new ProfileLine(new(30, 0), new(30, 20)),
            new ProfileLine(new(30, 20), new(0, 20)), new ProfileLine(new(0, 20), new(0, 0))]);
        var hole = new PlanarProfileLoop([new ProfileArc(new(10, 10), 2, .37, -Math.Tau)]);
        var body = BrepPrimitives.CreateProfilePrism(new(outer, [hole]), Frame3d.Identity, 0, 10);
        var wall = Enumerable.Range(0, body.Faces.Length).Single(i => body.GetFace(new(i)).SurfaceLabel is CylinderFaceLabel);
        var record = BrepConverter.ToRecordWithRadialUses(body);
        return (record, BrepConverter.ToKernel(record, validateTopology: true), new(wall));
    }

    private static bool IsExterior(Brep body, Point3d point)
    {
        var hit = body.ClassifyPoint(point, includeBoundary: false);
        return hit.Region is { } region && body.GetRegion(region).IsExterior;
    }
}
