// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Uses the saved circular loft from SolidCore gallery #15858 and its rig measurements.

using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class TryRoundSelectedEdgesConicalLoftRimTests
{
    private static readonly BrepEdgeId Rim = new(1);
    private const double Radius = 2;

    /// <summary>Rounds the archived larger end while retaining the far cap, seam clock, and analytic toroidal support.</summary>
    [Test]
    public async Task Should_round_the_closed_circular_loft_rim()
    {
        var input = ReadInput();
        var before = JsonSerializer.Serialize(input);
        var source = BrepConverter.ToKernel(input, validateTopology: true);
        await Assert.That(source.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(source.GetFace(new(0)).SurfaceLabel).IsNull();
        var owners = source.GetRadialEdgeUses(Rim).ToArray();
        await Assert.That(owners.Length).IsEqualTo(2);
        var farFace = Enumerable.Range(0, source.Faces.Length).Select(i => new BrepFaceId(i))
            .Single(id => owners.All(owner => owner.Face != id));
        var normalized = BrepConverter.ToRecordWithRadialUses(source);
        if (!BrepOperations.TryRoundSelectedEdges(input, [new(Rim, Radius)], out var record, out var faces))
            throw new InvalidOperationException("The archived conical loft rim cannot take its R2 round.");

        record.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(record, validateTopology: true);
        var report = result.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(report.IsValid).IsTrue().Because(string.Join(" | ", report.Findings));
        await Assert.That(result.IsManifoldSolid).IsTrue();
        await Assert.That(result.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((result.Faces.Length, result.Edges.Length, result.Vertices.Length)).IsEqualTo((4, 5, 3));
        await Assert.That(faces.SequenceEqual([new BrepFaceId(3)])).IsTrue();
        if (result.GetFace(faces[0]).SurfaceLabel is not TorusFaceLabel torus)
            throw new InvalidOperationException("The round must retain its toroidal support after Record exchange.");

        var (area, volume, capRadius, wallContact) = IndependentMeasures();
        await Assert.That(torus.MinorRadius).IsEqualTo(Radius);
        await Assert.That(torus.MajorRadius).IsEqualTo(capRadius).Within(1e-8);
        var actualArea = result.GetSurfaceArea(1e-8);
        var actualVolume = result.GetVolume(1e-8);
        await Assert.That(actualArea).IsEqualTo(8451.221606006366).Within(1e-5);
        await Assert.That(actualVolume).IsEqualTo(57992.33629177003).Within(1e-5);
        await Assert.That(actualArea).IsEqualTo(area).Within(1e-5);
        await Assert.That(actualVolume).IsEqualTo(volume).Within(1e-5);
        for (var i = 0; i < result.Edges.Length; i++)
            await Assert.That(result.TryBoundEdgeTrimGap(new(i), 1e-8, out _)).IsTrue().Because($"Edge {i} lost its paired trim lift.");

        var mainSeam = result.GetEdge(new(0));
        var originalSeam = source.GetEdge(new(0));
        await Assert.That(mainSeam.Interval.Min).IsEqualTo(originalSeam.Interval.Min);
        await Assert.That(mainSeam.Interval.Max).IsEqualTo((wallContact + 30) / 60).Within(1e-10);
        await Assert.That(record.Edges[0].NativeCarrier?.Kind).IsEqualTo((NativeEdgeCarrierKind?)NativeEdgeCarrierKind.Spline);
        var seamUses = result.GetRadialEdgeUses(new(0)).ToArray();
        await Assert.That(seamUses.Length).IsEqualTo(2);
        foreach (var use in seamUses)
        {
            var saved = record.Loops[record.Faces[use.Face.Index].Loops[use.LoopIndex]].Trims[use.TrimIndex];
            var loop = result.GetFace(use.Face).Loops[use.LoopIndex];
            var trim = result.GetLoopTrim(new(use.Face, false), loop, use.TrimIndex);
            await Assert.That(saved.ParameterCurve is SplineCurve2dRecord { Degree: 1 } && saved.ParameterInterval is null).IsTrue();
            await Assert.That(trim.ParameterCurve is BSplineCurve2d uv && uv.DomainStart == mainSeam.Interval.Min &&
                uv.DomainEnd == mainSeam.Interval.Max).IsTrue();
        }
        var stationA = mainSeam.Curve.Evaluate(mainSeam.Interval.Min);
        var stationB = mainSeam.Curve.Evaluate(mainSeam.Interval.Max, SplineKnotSide.Left);
        await Assert.That(Math.Max(stationA.X, stationB.X)).IsEqualTo(wallContact).Within(1e-8);
        await Assert.That(result.GetEdge(Rim).Interval).IsEqualTo(source.GetEdge(Rim).Interval);
        await Assert.That(JsonSerializer.Serialize(record.Faces[farFace.Index]))
            .IsEqualTo(JsonSerializer.Serialize(normalized.Faces[farFace.Index]));
        await Assert.That(JsonSerializer.Serialize(record.Edges[2])).IsEqualTo(JsonSerializer.Serialize(normalized.Edges[2]));
        await Assert.That(IsMaterial(result, new(29.8, 17.9, 20))).IsTrue();
        await Assert.That(IsMaterial(result, new(29.8, 19.5, 20))).IsFalse();
        await Assert.That(IsMaterial(result, new(27.4, 19.6, 20))).IsTrue();
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(before);
    }

    /// <summary>Refuses a round that would consume the conical support's complete smaller end.</summary>
    [Test]
    public async Task Should_refuse_a_round_past_the_conical_wall()
    {
        var input = ReadInput();
        var before = JsonSerializer.Serialize(input);
        var success = BrepOperations.TryRoundSelectedEdges(input, [new(Rim, 40)], out var result, out var faces);
        await Assert.That(success).IsFalse();
        await Assert.That(result).IsNull();
        await Assert.That(faces.IsEmpty).IsTrue();
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(before);
    }

    private static BrepRecord ReadInput()
    {
        const string fixture = "15858-round-circle-loft-larger-end-rim.bodies.json.gz";
        var bytes = File.ReadAllBytes(Path.Combine(AppContext.BaseDirectory, "Reference", fixture));
        if (System.Convert.ToHexString(SHA256.HashData(bytes)) != "3FB518A76AB724FA99817359CD868245FEF7A8D2C499EBAAD24BF2D20926183E")
            throw new InvalidDataException("The saved #15858 loft differs from the pinned archive.");
        using var archive = new GZipStream(new MemoryStream(bytes), CompressionMode.Decompress);
        using var json = JsonDocument.Parse(archive);
        var source = BrepConverter.FromSolidCoreRecord(json.RootElement.GetProperty("b2"));
        source.ValidateTopology(requireMatchingTrimParameters: true);
        return source;
    }

    private static bool IsMaterial(Brep body, Point3d point) =>
        body.ClassifyPoint(point).Region is { } region && !body.GetRegion(region).IsVoid;

    private static (double Area, double Volume, double CapRadius, double WallContact) IndependentMeasures()
    {
        const double small = 15;
        const double big = 20;
        const double slope = (big - small) / 60;
        var normal = double.Hypot(1, slope);
        var centerRadius = big - slope * Radius - Radius * normal;
        var start = -Radius * slope / normal;
        var wallContact = 30 - Radius + start;
        var wallRadius = centerRadius + Radius / normal;
        var coneLength = wallContact + 30;
        var arc = Math.PI / 2 + Math.Atan(slope);
        var area = Math.PI * (small * small + centerRadius * centerRadius +
            (small + wallRadius) * coneLength * normal +
            2 * Radius * (centerRadius * arc + Radius - start));
        var ringVolume = (centerRadius * centerRadius + Radius * Radius) * (Radius - start) +
            2 * centerRadius * (DiskIntegral(Radius) - DiskIntegral(start)) -
            (Radius * Radius * Radius - start * start * start) / 3;
        var volume = Math.PI * (coneLength * (small * small + small * wallRadius + wallRadius * wallRadius) / 3 + ringVolume);
        return (area, volume, centerRadius, wallContact);

        static double DiskIntegral(double x) =>
            .5 * (x * Math.Sqrt(Radius * Radius - x * x) + Radius * Radius * Math.Asin(x / Radius));
    }
}