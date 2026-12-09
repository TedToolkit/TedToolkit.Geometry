// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays SolidCore's saved boss root, boss cap, and bore-mouth round fixtures.

using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class TryRoundSelectedEdgesBossAndBoreRimsTests
{
    private const string BossFixture = "every-boss-root-round-r2";
    private const string BoreFixture = "every-hole-top-rim-r1";
    private const int FarFace = 1;
    private const int FarEdge = 0;
    private const int FarVertex = 0;
    private const double Reach = 1e-8;

    /// <summary>Preserves the native rim and seam clocks while rounding in place on three stock-and-cylinder arrangements.</summary>
    [Test]
    [Arguments(0)]
    [Arguments(1)]
    [Arguments(2)]
    public async Task Should_round_the_native_boss_or_bore_rim(int caseIndex)
    {
        var data = ReadCase(caseIndex);
        var record = ReadSource(data.Fixture);
        var input = record with
        {
            Faces = record.Faces.SetItem(FarFace, record.Faces[FarFace] with { MassAttribute = new(.23, .4) }),
            Edges = record.Edges.SetItem(FarEdge, record.Edges[FarEdge] with { MassAttribute = new(.17, .3) }),
            Vertices = record.Vertices.SetItem(FarVertex, record.Vertices[FarVertex] with { MassAttribute = new(.13, .2) }),
        };
        input.ValidateTopology(requireMatchingTrimParameters: true);
        var before = JsonSerializer.Serialize(input);
        var source = BrepConverter.ToKernel(input, validateTopology: true);
        var normalized = BrepConverter.ToRecordWithRadialUses(source);
        var rim = new BrepEdgeId(data.Rim);
        var seam = new BrepEdgeId(data.Seam);
        await Assert.That(source.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(normalized.Edges[data.Seam].NativeCarrier?.Kind).IsEqualTo((NativeEdgeCarrierKind?)NativeEdgeCarrierKind.BareLine);
        if (!BrepOperations.TryRoundSelectedEdges(input, [new(rim, data.Radius)], out var rounded, out var roundFaces))
            throw new InvalidOperationException("The selected native circular rim cannot be rounded.");

        rounded.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(rounded, validateTopology: true);
        var full = result.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(full.IsValid).IsTrue().Because(string.Join(" | ", full.Findings));
        await Assert.That(result.IsManifoldSolid).IsTrue();
        await Assert.That(result.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((result.Faces.Length, result.Edges.Length, result.Vertices.Length)).IsEqualTo((data.FaceCount, 17, 11));
        await Assert.That(roundFaces.SequenceEqual([new BrepFaceId(source.Faces.Length)])).IsTrue();
        await Assert.That(result.GetFace(roundFaces[0]).SurfaceLabel is TorusFaceLabel torus && torus.MinorRadius == data.Radius).IsTrue();
        await Assert.That(rounded.Edges[data.Rim].CurveLabel is CircleRecord).IsTrue();
        await Assert.That(result.GetEdge(rim).Interval).IsEqualTo(source.GetEdge(rim).Interval);
        await Assert.That(result.GetEdge(seam).Interval.Min).IsEqualTo(data.SeamStart).Within(Reach);
        await Assert.That(result.GetEdge(seam).Interval.Max).IsEqualTo(data.SeamEnd).Within(Reach);
        await Assert.That(rounded.Edges[data.Seam].NativeCarrier?.Kind).IsEqualTo((NativeEdgeCarrierKind?)NativeEdgeCarrierKind.BareLine);
        await Assert.That(rounded.Edges[data.Seam].NativeCarrier?.BareLineBasis)
            .IsEqualTo(normalized.Edges[data.Seam].NativeCarrier?.BareLineBasis);
        var seamClock = result.GetEdge(seam).Interval;
        var seamUses = result.GetRadialEdgeUses(seam).ToArray();
        await Assert.That(seamUses.Length).IsEqualTo(2);
        foreach (var use in seamUses)
        {
            var saved = rounded.Loops[rounded.Faces[use.Face.Index].Loops[use.LoopIndex]].Trims[use.TrimIndex];
            var loop = result.GetFace(use.Face).Loops[use.LoopIndex];
            var trim = result.GetLoopTrim(new(use.Face, false), loop, use.TrimIndex);
            await Assert.That(saved.ParameterCurve is SplineCurve2dRecord { Degree: 1 } && saved.ParameterInterval is null).IsTrue();
            await Assert.That(trim.ParameterCurve is BSplineCurve2d uv && uv.DomainStart == seamClock.Min &&
                uv.DomainEnd == seamClock.Max).IsTrue();
        }
        await Assert.That(result.TryBoundEdgeTrimGap(seam, Reach, out _)).IsTrue();
        await Assert.That(result.TryBoundEdgeTrimGap(rim, Reach, out _)).IsTrue();
        await Assert.That(result.GetSurfaceArea(Reach)).IsEqualTo(data.Area).Within(1e-4);
        var volume = result.GetVolume(Reach);
        await Assert.That(volume).IsEqualTo(data.NativeVolume).Within(1e-4);
        await Assert.That(volume).IsEqualTo(data.AnalyticVolume).Within(1e-4);
        await Assert.That(IsMaterial(result, data.Inside)).IsTrue();
        await Assert.That(IsMaterial(result, data.Outside)).IsFalse();

        await Assert.That(JsonSerializer.Serialize(rounded.Faces[FarFace])).IsEqualTo(JsonSerializer.Serialize(normalized.Faces[FarFace]));
        await Assert.That(JsonSerializer.Serialize(rounded.Edges[FarEdge])).IsEqualTo(JsonSerializer.Serialize(normalized.Edges[FarEdge]));
        await Assert.That(JsonSerializer.Serialize(rounded.Vertices[FarVertex])).IsEqualTo(JsonSerializer.Serialize(normalized.Vertices[FarVertex]));
        foreach (var loop in normalized.Faces[FarFace].Loops)
            await Assert.That(JsonSerializer.Serialize(rounded.Loops[loop])).IsEqualTo(JsonSerializer.Serialize(normalized.Loops[loop]));
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(before);
    }

    /// <summary>Does not split a selected rim whose mass has no established transfer to the two new rails.</summary>
    [Test]
    public async Task Should_refuse_a_boss_rim_with_its_own_mass_attribute()
    {
        var source = ReadSource(BossFixture);
        var input = source with { Edges = source.Edges.SetItem(4, source.Edges[4] with { MassAttribute = new(.1, .2) }) };
        var before = JsonSerializer.Serialize(input);
        var accepted = BrepOperations.TryRoundSelectedEdges(input, [new(new(4), 2)], out var rounded, out var faces);
        await Assert.That(accepted).IsFalse();
        await Assert.That(rounded).IsNull();
        await Assert.That(faces.IsEmpty).IsTrue();
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(before);
    }

    private static bool IsMaterial(Brep body, Point3d point) =>
        body.ClassifyPoint(point).Region is { } region && !body.GetRegion(region).IsVoid;

    private static BrepRecord ReadSource(string fixture)
    {
        var path = Path.Combine(AppContext.BaseDirectory, "Reference", fixture + ".bodies.json.gz");
        var bytes = File.ReadAllBytes(path);
        var expectedHash = fixture == BossFixture ? "ABDEC070441AA2726C523D1DED17AC33E35EAC7A5741FE3C8AC803E0BE24C840" :
            "023E9497D93C1F96403BCA157182485FEBF0E8FB7E615BB50C4240B7C89639B3";
        if (System.Convert.ToHexString(SHA256.HashData(bytes)) != expectedHash)
            throw new InvalidDataException("The saved round stock differs from the pinned archive.");
        using var archive = new GZipStream(new MemoryStream(bytes), CompressionMode.Decompress);
        using var json = JsonDocument.Parse(archive);
        return BrepConverter.FromSolidCoreRecord(json.RootElement.GetProperty("b12"));
    }

    private static RimCase ReadCase(int index)
    {
        var boss = 24000 + 640 * Math.PI;
        var spandrel = 1 - Math.PI / 4;
        var moment = 5d / 6 - Math.PI / 4;
        return index switch
        {
            0 => new(BossFixture, 4, 13, 2, 9, 2, 10, 7261.285870930949, 26056.177042191808,
                boss + 2 * Math.PI * (32 * spandrel + 8 * moment), new(38.5, 20, 10.25), new(39.8, 20, 10.25)),
            1 => new(BossFixture, 14, 13, 2, 9, 0, 8, 7257.727259404446, 25969.88052356468,
                boss - 2 * Math.PI * (32 * spandrel - 8 * moment), new(36.5, 20, 19.8), new(37.5, 20, 19.8)),
            2 => new(BoreFixture, 4, 14, 1, 8, 1, 10, 4944.040628049523, 15207.55873555807,
                16000 - 250 * Math.PI - 2 * Math.PI * (5 * spandrel + moment), new(25.6, 20, 9.8), new(25.2, 20, 9.8)),
            _ => throw new ArgumentOutOfRangeException(nameof(index)),
        };
    }

    private readonly record struct RimCase(string Fixture, int Rim, int Seam, double Radius, int FaceCount,
        double SeamStart, double SeamEnd, double Area, double NativeVolume, double AnalyticVolume, Point3d Inside, Point3d Outside);
}