// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Reuses the original operands in SolidCore gallery #23492 A1.

using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class RevolvedSegmentCapBooleanTests
{
    private const string Archive = "23492-revolved-segment-joined-to-a-cylinder-on-its-end-disc.bodies.json.gz";
    private const string ArchiveHash = "61AD84F4C46F483317B2278A1ADC4A93683F4E4696B1D9C0343CC863195EE036";

    /// <summary>Removes the covered disk segment and retains the two authored arc clocks.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_join_the_quarter_turned_segment_to_the_larger_disk_in_either_order(bool reversed)
    {
        var (fan, cylinder) = await ReadOperands();
        var (first, second) = reversed ? (cylinder, fan) : (fan, cylinder);
        var beforeFirst = JsonSerializer.Serialize(first);
        var beforeSecond = JsonSerializer.Serialize(second);
        var casePath = Path.Combine(AppContext.BaseDirectory, "Reference",
            "23492-revolved-segment-joined-to-a-cylinder-on-its-end-disc.json");
        var caseBytes = await File.ReadAllBytesAsync(casePath);
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(caseBytes)))
            .IsEqualTo("FFBA4966BE4F05AE2097542B814D36888BC62C230D965978C5E2C88F33A37083");
        using var nativeCase = JsonDocument.Parse(caseBytes);
        var native = nativeCase.RootElement.GetProperty("rig").GetProperty("measured");
        var capArea = 400d * Math.Acos(.9) - 18 * Math.Sqrt(76);

        var result = BrepOperations.Boolean(first, second, BrepBooleanOperation.Union);
        result.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(result, validateTopology: true);
        var full = body.CheckBrep(BrepValidationLevel.Full);
        var expectedVolume = native.GetProperty("volume_mm3").GetDouble();
        var expectedArea = native.GetProperty("area_mm2").GetDouble();

        await Assert.That(full.IsValid).IsTrue().Because(string.Join(" | ", full.Findings));
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((
            native.GetProperty("faces").GetInt32(), native.GetProperty("edges").GetInt32(), native.GetProperty("vertices").GetInt32()));
        await Assert.That(body.GetVolume(1e-9)).IsEqualTo(expectedVolume).Within(expectedVolume * 1e-9);
        await Assert.That(body.GetSurfaceArea(1e-9)).IsEqualTo(expectedArea).Within(expectedArea * 1e-9);

        var residue = new BrepFaceId(Enumerable.Range(0, body.Faces.Length).Single(index =>
            body.GetFace(new(index)).Plane is { Origin.X: 0, AxisU.X: 0, AxisV.X: 0 }));
        var remaining = body.GetFaceEdgeIds(residue);
        var residualCircle = body.GetEdge(remaining.Single(edge => body.GetEdge(edge).CurveLabel is Circle3d));
        await Assert.That(remaining.Length).IsEqualTo(2);
        await Assert.That(body.GetFaceArea(residue, 1e-9)).IsEqualTo(capArea).Within(1e-6);
        await Assert.That(residualCircle.Interval.Min).IsEqualTo(73.22030584137201).Within(2e-8);
        await Assert.That(residualCircle.Interval.Max).IsEqualTo(90.75694872280539).Within(2e-8);
        var cylinderWall = new BrepFaceId(Enumerable.Range(0, body.Faces.Length).Single(index =>
            body.GetFace(new(index)).SurfaceLabel is CylinderFaceLabel));
        var turnedWall = new BrepFaceId(Enumerable.Range(0, body.Faces.Length).Single(index =>
            body.GetFace(new(index)) is { SurfaceLabel: null, Plane: null }));
        var sewn = body.GetFaceEdgeIds(cylinderWall).Intersect(body.GetFaceEdgeIds(turnedWall)).Select(body.GetEdge)
            .OrderBy(edge => edge.Interval.Min).ToArray();
        await Assert.That(sewn.Length).IsEqualTo(2);
        await Assert.That((sewn[0].Interval.Min, sewn[1].Interval.Max)).IsEqualTo((0d, 1d));
        await Assert.That(sewn[0].Interval.Max).IsEqualTo(sewn[1].Interval.Min);
        await Assert.That(sewn[0].Interval.Max).IsEqualTo(.3236915819498518).Within(1e-10);

        var sampleCount = 0;
        var maximumGap = 0d;
        for (var index = 0; index < body.Edges.Length; index++)
        {
            var edgeId = new BrepEdgeId(index);
            var edge = body.GetEdge(edgeId);
            var uses = body.GetRadialEdgeUses(edgeId).ToArray();
            await Assert.That(uses.Length).IsEqualTo(2);
            foreach (var use in uses)
            {
                var face = body.GetFace(use.Face);
                var trim = body.GetLoopTrim(new(use.Face, false), face.Loops[use.LoopIndex], use.TrimIndex);
                var paired = trim with { IsReversed = false };
                for (var point = 0; point <= 16; point++)
                {
                    var fraction = point / 16d;
                    var uv = body.EvaluateParameterTrim(paired, fraction);
                    Point3d lift;
                    if (face.Plane is { } plane)
                        lift = plane.Evaluate(uv.X, uv.Y);
                    else
                    {
                        var u = Math.Clamp(uv.X, face.Surface.DomainU.Start, face.Surface.DomainU.End);
                        var v = Math.Clamp(uv.Y, face.Surface.DomainV.Start, face.Surface.DomainV.End);
                        await Assert.That(Math.Max(Math.Abs(u - uv.X), Math.Abs(v - uv.Y))).IsLessThanOrEqualTo(1e-12);
                        lift = face.Surface.Evaluate(u, v);
                    }
                    maximumGap = Math.Max(maximumGap, lift.OffsetFrom(edge.Curve.Evaluate(edge.Interval.Evaluate(fraction))).Length);
                    sampleCount++;
                }
            }
        }
        await Assert.That(sampleCount).IsEqualTo(238);
        await Assert.That(maximumGap).IsLessThanOrEqualTo(1e-8);
        await Assert.That(JsonSerializer.Serialize(first)).IsEqualTo(beforeFirst);
        await Assert.That(JsonSerializer.Serialize(second)).IsEqualTo(beforeSecond);
    }

    /// <summary>The opposite interiors are disjoint with the shared cap plane or a positive gap.</summary>
    [Test]
    [Arguments(false, 0d)]
    [Arguments(true, 0d)]
    [Arguments(false, .01)]
    public async Task Should_return_an_empty_intersection_at_or_away_from_the_opposed_caps(bool reversed, double gap)
    {
        var (fan, cylinder) = await ReadOperands();
        if (gap != 0)
            fan = BrepConverter.ToRecordWithRadialUses(BrepConverter.ToKernel(fan, validateTopology: true).Translate(new(gap, 0, 0)));
        var (first, second) = reversed ? (cylinder, fan) : (fan, cylinder);
        var beforeFirst = JsonSerializer.Serialize(first);
        var beforeSecond = JsonSerializer.Serialize(second);

        var intersection = BrepOperations.Boolean(first, second, BrepBooleanOperation.Intersection);
        intersection.ValidateTopology(requireMatchingTrimParameters: true);

        await Assert.That((intersection.Faces.Length, intersection.Edges.Length, intersection.Vertices.Length)).IsEqualTo((0, 0, 0));
        await Assert.That(intersection.Regions.Single().IsExterior).IsTrue();
        await Assert.That(JsonSerializer.Serialize(first)).IsEqualTo(beforeFirst);
        await Assert.That(JsonSerializer.Serialize(second)).IsEqualTo(beforeSecond);
    }

    private static async Task<(BrepRecord Fan, BrepRecord Cylinder)> ReadOperands()
    {
        using var file = File.OpenRead(Path.Combine(AppContext.BaseDirectory, "Reference", Archive));
        var hash = System.Convert.ToHexString(await SHA256.HashDataAsync(file));
        await Assert.That(hash).IsEqualTo(ArchiveHash);
        file.Position = 0;
        using var gzip = new GZipStream(file, CompressionMode.Decompress);
        using var document = await JsonDocument.ParseAsync(gzip);
        var root = document.RootElement;
        return (BrepConverter.FromSolidCoreRecord(root.GetProperty("b55")), BrepConverter.FromSolidCoreRecord(root.GetProperty("b56")));
    }
}
