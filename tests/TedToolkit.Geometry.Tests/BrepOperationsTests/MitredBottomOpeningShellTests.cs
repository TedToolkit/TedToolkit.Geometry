// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the archived SolidCore gallery shell #316 with a bottom round larger than the wall.

using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class MitredBottomOpeningShellTests
{
    [Test]
    public async Task Should_keep_the_native_bottom_rim_and_step_to_four_inset_mitred_rounds()
    {
        var record = await ReadNativeRoundedStock();
        var before = JsonSerializer.Serialize(record);
        var stock = BrepConverter.ToKernel(record, validateTopology: true);
        var opening = new BrepFaceId(4);

        var output = BrepOperations.Shell(record, -2, [opening]);
        output.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(output, validateTopology: true);
        await Assert.That(result.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(result.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((result.Faces.Length, result.Edges.Length, result.Vertices.Length)).IsEqualTo((22, 44, 24));
        await Assert.That(result.GetVolume(1e-8)).IsEqualTo(4446.399481578231).Within(2e-4);
        await Assert.That(result.GetSurfaceArea(1e-7)).IsEqualTo(4714.666149369708).Within(2e-4);

        var old = BrepConverter.ToRecordWithRadialUses(stock);
        var retainedForms = output.Faces.Select(face => JsonSerializer.Serialize(face with { Loops = [] })).ToArray();
        var oldFaces = old.Faces.Select(face => Array.IndexOf(retainedForms, JsonSerializer.Serialize(face with { Loops = [] }))).ToArray();
        await Assert.That(oldFaces.Where((_, i) => i != opening.Index).Distinct().Count()).IsEqualTo(9);
        await Assert.That(oldFaces.Where((_, i) => i != opening.Index).All(i => i >= 0)).IsTrue();
        await Assert.That(oldFaces[opening.Index]).IsEqualTo(-1);
        foreach (var id in stock.GetFaceEdgeIds(opening).ToArray())
        {
            var edge = old.Edges[id.Index];
            var curve = JsonSerializer.Serialize(edge.Curve);
            var mate = Enumerable.Range(0, output.Edges.Length).Single(i => output.Edges[i].Start == edge.Start &&
                output.Edges[i].End == edge.End && JsonSerializer.Serialize(output.Edges[i].Curve) == curve);
            var previousUses = stock.GetRadialEdgeUses(id).ToArray();
            var previousSide = previousUses.Single(use => use.Face != opening);
            var uses = result.GetRadialEdgeUses(new(mate)).ToArray();
            await Assert.That(uses.Length).IsEqualTo(2);
            await Assert.That(uses.Any(use => use.Face.Index == oldFaces[previousSide.Face.Index] && use.IsUpper == previousSide.IsUpper)).IsTrue();
            await Assert.That(result.TryBoundEdgeTrimGap(new(mate), 1e-5, out _)).IsTrue();
        }

        var inset = 2.4 - Math.Sqrt(.4 * .4 - .276 * .276);
        await Assert.That(InMaterial(result, new(2.3, 15, 1))).IsTrue();
        await Assert.That(InMaterial(result, new(2.5, 15, 1))).IsFalse();
        await Assert.That(InMaterial(result, new(inset - .04, 15, 2.124))).IsTrue();
        await Assert.That(InMaterial(result, new(inset + .04, 15, 2.124))).IsFalse();
        await Assert.That(InMaterial(result, new(1.9, 15, 3))).IsTrue();
        await Assert.That(InMaterial(result, new(2.1, 15, 3))).IsFalse();
        await Assert.That(JsonSerializer.Serialize(record)).IsEqualTo(before);
    }

    /// <summary>Verifies the distinct operand rim origins of the four new step walls and the displaced inner supports.</summary>
    [Test]
    public async Task Should_trace_each_step_to_its_old_rim_and_leave_new_corner_edges_without_a_source()
    {
        var source = await ReadNativeRoundedStock();
        var snapshot = JsonSerializer.Serialize(source);
        var ordinary = BrepOperations.Shell(source, -2, [new BrepFaceId(4)]);
        var tracked = BrepOperations.ShellWithHistory(source, -2, [new BrepFaceId(4)]);
        tracked.Body.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(JsonSerializer.Serialize(tracked.Body)).IsEqualTo(JsonSerializer.Serialize(ordinary));
        var result = BrepConverter.ToKernel(tracked.Body, validateTopology: true);
        await Assert.That(result.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        var history = tracked.History;
        history.ValidateCounts(new(result.Faces.Length, result.Edges.Length), [new(source.Faces.Length, source.Edges.Length)]);

        var kept = history.Faces.Where(face => face.Change == BrepHistoryChange.Kept).ToArray();
        var expectedKept = Enumerable.Range(0, source.Faces.Length).Where(i => i != 4).Select(i => BrepHistoryFaceOrigin.Face(0, i));
        await Assert.That(kept.Select(face => face.Origins.Single()).Order().SequenceEqual(expectedKept)).IsTrue();
        await Assert.That(history.Faces.Count(face => face.Change == BrepHistoryChange.Generated)).IsEqualTo(13);
        await Assert.That(history.Faces.Any(face => face.Origins.Contains(BrepHistoryFaceOrigin.Offset(0, 4)))).IsFalse();

        (bool X, double Step, double Wall, int Rim, int Round, int Side)[] sides =
            [(true, 2.4, 2, 2, 0, 8), (false, 2.4, 2, 5, 1, 7),
             (true, 37.6, 38, 8, 2, 6), (false, 27.6, 28, 11, 3, 5)];
        var seenCorners = new HashSet<BrepEdgeId>();
        foreach (var (x, step, wall, rim, round, flank) in sides)
        {
            var stepId = FindFace(BrepHistoryFaceOrigin.Edge(0, rim));
            var roundId = FindFace(BrepHistoryFaceOrigin.Offset(0, round));
            var inward = result.GetFace(FindFace(BrepHistoryFaceOrigin.Offset(0, flank)));
            var cylinder = result.GetFace(roundId).SurfaceLabel as CylinderFaceLabel;
            await Assert.That(cylinder).IsNotNull();
            await Assert.That(cylinder?.Radius ?? double.NaN).IsEqualTo(.4).Within(1e-7);
            await Assert.That(inward.Surface.ControlPoints.ToArray().All(point => Near(x ? point.X : point.Y, wall))).IsTrue();

            var stepFace = result.GetFace(stepId);
            await Assert.That(stepFace.Surface.ControlPoints.ToArray().All(point => Near(x ? point.X : point.Y, step))).IsTrue();
            var stepEdges = result.GetFaceEdgeIds(stepId);
            await Assert.That(stepEdges.Length).IsEqualTo(4);
            var rails = 0;
            foreach (var edge in stepEdges)
            {
                var shape = result.GetEdge(edge);
                var a = result.GetVertex(shape.StartVertex!.Value).Point;
                var b = result.GetVertex(shape.EndVertex!.Value).Point;
                if (Near(a.Z, b.Z))
                {
                    rails++;
                    await Assert.That(Near(a.Z, 0) || Near(a.Z, 2)).IsTrue();
                    await Assert.That(history.Edges[edge.Index].Origins.SequenceEqual([new BrepHistoryEdgeOrigin.Edge(0, rim)])).IsTrue();
                    if (Near(a.Z, 2))
                        await Assert.That(result.GetRadialEdgeUses(edge).ToArray().Any(use => use.Face == roundId)).IsTrue();
                }
                else
                {
                    await Assert.That(Near(Math.Min(a.Z, b.Z), 0) && Near(Math.Max(a.Z, b.Z), 2)).IsTrue();
                    await Assert.That(history.Edges[edge.Index].Origins.IsEmpty).IsTrue();
                    seenCorners.Add(edge);
                }
            }
            await Assert.That(rails).IsEqualTo(2);
        }

        var roof = result.GetFace(FindFace(BrepHistoryFaceOrigin.Offset(0, 9)));
        await Assert.That(roof.Surface.ControlPoints.ToArray().All(point => Near(point.Z, 8))).IsTrue();
        await Assert.That(seenCorners.Count).IsEqualTo(4);
        var origins = history.Edges.SelectMany(edge => edge.Origins).OfType<BrepHistoryEdgeOrigin.Edge>().ToArray();
        await Assert.That(origins.Length).IsEqualTo(40);
        await Assert.That(Enumerable.Range(0, source.Edges.Length).All(i =>
            origins.Count(origin => origin.OperandIndex == 0 && origin.EdgeIndex == i) == 2)).IsTrue();
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(snapshot);

        BrepFaceId FindFace(BrepHistoryFaceOrigin origin) => new(Enumerable.Range(0, result.Faces.Length).Single(i =>
            history.Faces[i].Change == BrepHistoryChange.Generated && history.Faces[i].Origins.SequenceEqual([origin])));

        static bool Near(double x, double y) => Math.Abs(x - y) < 1e-7;
    }

    private static async Task<BrepRecord> ReadNativeRoundedStock()
    {
        const string archive = "316-shell-open-beside-a-bottom-round-r2-4-larger-than-the-wall-steps.bodies.json.gz";
        var bytes = await File.ReadAllBytesAsync(Path.Combine(AppContext.BaseDirectory, "Reference", archive));
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(bytes)))
            .IsEqualTo("D569DB5FD90ADF942BC736A971F23D17E305E1AADDEBDFBBBC5F39B2465235C1");
        using var decompressed = new GZipStream(new MemoryStream(bytes), CompressionMode.Decompress);
        using var data = await JsonDocument.ParseAsync(decompressed);
        var record = BrepConverter.FromSolidCoreRecord(data.RootElement.GetProperty("b7"));
        record.ValidateTopology(requireMatchingTrimParameters: true);
        return record;
    }

    private static bool InMaterial(Brep body, Point3d point) =>
        body.ClassifyPoint(point, includeBoundary: false).Region is { } id && body.GetRegion(id) is
            { IsExterior: false, IsVoid: false };
}
