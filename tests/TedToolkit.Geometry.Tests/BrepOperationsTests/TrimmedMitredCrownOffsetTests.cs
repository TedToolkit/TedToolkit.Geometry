// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class TrimmedMitredCrownOffsetTests
{
    /// <summary>Replays the four below-floor offsets in native issue_2020_offset_mitred_below_depth.</summary>
    [Test]
    [Arguments(-7.5)]
    [Arguments(-8d)]
    [Arguments(-9d)]
    [Arguments(-9.5)]
    public async Task Should_trim_the_translated_crown_rounds_at_the_stationary_base(double distance)
    {
        var source = await ReadStock();
        var snapshot = JsonSerializer.Serialize(source);
        var stock = BrepConverter.ToKernel(source, validateTopology: true);
        var portable = BrepOperations.OffsetFaces(source, [new BrepFaceId(9)], distance);
        portable.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(portable, validateTopology: true);
        var report = result.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(report.IsValid).IsTrue().Because(string.Join(" | ", report.Findings));
        await Assert.That(result.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(result.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((result.Faces.Length, result.Edges.Length, result.Vertices.Length)).IsEqualTo((6, 12, 8));
        await Assert.That(result.Tolerance).IsEqualTo(stock.Tolerance);

        var h = 10 + distance;
        var q = 3 - h;
        var s = Math.Sqrt(9 - q * q);
        var inset = 3 - s;
        Point3d[] corners =
        [
            new(inset, inset, 0), new(40 - inset, inset, 0), new(40 - inset, 30 - inset, 0), new(inset, 30 - inset, 0),
            new(3, 3, h), new(37, 3, h), new(37, 27, h), new(3, 27, h),
        ];
        foreach (var corner in corners)
            await Assert.That(result.Vertices.ToArray().Count(vertex => vertex.Point.OffsetFrom(corner).Length <= 1e-8)).IsEqualTo(1);

        var baseFace = result.Faces.ToArray().Single(face => face.Plane is not null &&
            face.NurbsForm.ControlPoints.ToArray().All(point => point.Z == 0));
        var baseBefore = stock.GetFace(new(5));
        await Assert.That(baseFace.ModeledDomain).IsEqualTo(baseBefore.ModeledDomain);
        await Assert.That(baseFace.NurbsForm.ControlPoints.SequenceEqual(baseBefore.NurbsForm.ControlPoints)).IsTrue();
        var heldRadii = stock.Faces.ToArray().Select(face => face.SurfaceLabel).OfType<CylinderFaceLabel>()
            .Select(cylinder => cylinder.Radius).Order().ToArray();
        var movedRounds = result.Faces.ToArray().Select(face => face.SurfaceLabel).OfType<CylinderFaceLabel>().ToArray();
        await Assert.That(movedRounds.Length).IsEqualTo(4);
        await Assert.That(movedRounds.All(cylinder => Math.Abs(cylinder.Radius - 3) <= 1e-8 &&
            Math.Abs(cylinder.Frame.Origin.Z - (7 + distance)) <= 1e-8)).IsTrue();
        await Assert.That(movedRounds.Select(cylinder => cylinder.Radius).Order().SequenceEqual(heldRadii)).IsTrue();

        var oldMitres = ReadMitres(stock);
        var mitres = ReadMitres(result);
        await Assert.That(oldMitres.Length).IsEqualTo(4);
        await Assert.That(mitres.Length).IsEqualTo(4);
        foreach (var id in mitres)
        {
            var edge = result.GetEdge(id);
            var original = oldMitres.Select(stock.GetEdge).Single(old => MatchesOriginalClock(old, edge, distance));
            await Assert.That(edge.Interval.Min).IsGreaterThan(original.Interval.Min);
            await Assert.That(edge.Interval.Max).IsEqualTo(original.Interval.Max);
            foreach (var use in result.GetRadialEdgeUses(id).ToArray())
            {
                var trim = result.GetLoop(result.GetFace(use.Face).Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
                await Assert.That(trim.ParameterCurve.DomainStart).IsEqualTo(edge.Interval.Min);
                await Assert.That(trim.ParameterCurve.DomainEnd).IsEqualTo(edge.Interval.Max);
                await Assert.That(trim.AuthoredUvCurve is { } held && held.DomainStart == original.Interval.Min &&
                    held.DomainEnd == original.Interval.Max).IsTrue();
            }
        }

        // Integrate the rectangular section (34 + 2 sqrt(9 - z²))(24 + 2 sqrt(9 - z²)) for q <= z <= 3.
        var volume = 852 * h - 4 * (27 - q * q * q) / 3 +
            116 * (9 * Math.PI / 4 - (q * s + 9 * Math.Asin(q / 3)) / 2);
        await Assert.That(result.GetVolume(1e-8)).IsEqualTo(volume).Within(1e-6 * volume);
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(snapshot);
    }

    /// <summary>Verifies that the tracked crown move attributes held edges and reports new base intersections without origins.</summary>
    [Test]
    [Arguments(-7d, 0)]
    [Arguments(-9d, 4)]
    public async Task Should_report_held_edge_sources_across_the_mitred_crown_wall_transition(double distance, int generatedCount)
    {
        var source = await ReadStock();
        var snapshot = JsonSerializer.Serialize(source);
        BrepFaceId[] selected = [new(9)];
        var ordinary = BrepOperations.OffsetFaces(source, selected, distance);
        var tracked = BrepOperations.OffsetFacesWithHistory(source, selected, distance);
        tracked.Body.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(JsonSerializer.Serialize(tracked.Body)).IsEqualTo(JsonSerializer.Serialize(ordinary));

        var history = tracked.History;
        history.ValidateCounts(new(tracked.Body.Faces.Length, tracked.Body.Edges.Length), [new(source.Faces.Length, source.Edges.Length)]);
        int[] expectedFaces = [0, 1, 2, 3, 5, 9];
        await Assert.That(history.Faces.Length).IsEqualTo(expectedFaces.Length);
        for (var i = 0; i < expectedFaces.Length; i++)
        {
            var face = expectedFaces[i];
            await Assert.That(history.Faces[i].Origins.Single()).IsEqualTo(BrepHistoryFaceOrigin.Face(0, face));
            await Assert.That(history.Faces[i].Change).IsEqualTo(face == selected[0].Index ? BrepHistoryChange.Modified : BrepHistoryChange.Kept);
        }

        var stock = BrepConverter.ToKernel(source, validateTopology: true);
        var result = BrepConverter.ToKernel(tracked.Body, validateTopology: true);
        var originalCrown = Enumerable.Range(0, stock.Edges.Length).Where(i =>
        {
            var edge = stock.GetEdge(new(i));
            return stock.GetVertex(edge.StartVertex!.Value).Point.Z > 0 && stock.GetVertex(edge.EndVertex!.Value).Point.Z > 0;
        }).ToArray();
        await Assert.That(history.Edges.Length).IsEqualTo(12);
        await Assert.That(history.Edges.Count(edge => edge.Origins.IsEmpty)).IsEqualTo(generatedCount);
        for (var i = 0; i < history.Edges.Length; i++)
        {
            var edge = result.GetEdge(new(i));
            var entry = history.Edges[i];
            var onBase = result.GetVertex(edge.StartVertex!.Value).Point.Z == 0 && result.GetVertex(edge.EndVertex!.Value).Point.Z == 0;
            var adjacentFaces = result.GetRadialEdgeUses(new(i)).ToArray().Select(use => use.Face.Index).Distinct().Order();
            await Assert.That(entry.Faces.SequenceEqual(adjacentFaces)).IsTrue();
            if (generatedCount != 0 && onBase)
                await Assert.That(entry.Origins.IsEmpty).IsTrue();
            else
            {
                var original = originalCrown.Single(index => MatchesOriginalClock(stock.GetEdge(new(index)), edge, distance));
                await Assert.That(entry.Origins.Single()).IsEqualTo(new BrepHistoryEdgeOrigin.Edge(0, original));
            }
        }
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(snapshot);
    }

    private static BrepEdgeId[] ReadMitres(Brep body) => Enumerable.Range(0, body.Edges.Length).Select(i => new BrepEdgeId(i))
        .Where(id => body.GetRadialEdgeUses(id) is [var a, var b] &&
            body.GetFace(a.Face).SurfaceLabel is CylinderFaceLabel && body.GetFace(b.Face).SurfaceLabel is CylinderFaceLabel).ToArray();

    private static bool MatchesOriginalClock(BrepEdge source, BrepEdge result, double offset)
    {
        if (!result.Interval.IsContainedBy(source.Interval) || source.Tolerance != result.Tolerance)
            return false;
        ReadOnlySpan<double> stations = [0, .21, .66, 1];
        foreach (var fraction in stations)
        {
            var t = result.Interval.Evaluate(fraction);
            if (source.Curve.Evaluate(t).Along(new(0, 0, 1), offset).OffsetFrom(result.Curve.Evaluate(t)).Length > 1e-8)
                return false;
        }
        return true;
    }

    private static async Task<BrepRecord> ReadStock()
    {
        const string archive = "4492-offset-top-face-of-block-with-rounded-top-edges.bodies.json.gz";
        const string archiveSha = "6AE2BA942693AD03E58EE576FB3012F8EAD691AD5A8C8802B60416EEBBA35F56";
        var bytes = await File.ReadAllBytesAsync(Path.Combine(AppContext.BaseDirectory, "Reference", archive));
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(bytes))).IsEqualTo(archiveSha);
        using var compressed = new MemoryStream(bytes);
        using var stream = new GZipStream(compressed, CompressionMode.Decompress);
        using var document = await JsonDocument.ParseAsync(stream);
        var source = BrepConverter.FromSolidCoreRecord(document.RootElement.GetProperty("b12"));
        source.ValidateTopology(requireMatchingTrimParameters: true);
        return source;
    }
}
