// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Uses SolidCore gallery #1213 and its independent rig measurements.

using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class TryRoundSelectedEdgesBentTubeRimTests
{
    private const string Fixture = "1213-round-end-circle-of-bent-tube";
    private static readonly BrepEdgeId SelectedRim = new(2);
    private static readonly BrepFaceId Wall = new(0);
    private static readonly BrepFaceId Cap = new(1);

    /// <summary>Closes the bent-tube end round with its procedural definition and preserves the distant cap and wall seam.</summary>
    [Test]
    public async Task Should_round_the_periodic_bent_tube_end_in_its_portable_record()
    {
        var input = ReadSource();
        var before = JsonSerializer.Serialize(input);
        var source = BrepConverter.ToKernel(input, validateTopology: true);
        await Assert.That(source.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        if (!BrepOperations.TryRoundSelectedEdges(input, [new(SelectedRim, 3)], out var record, out var faces))
            throw new InvalidOperationException("The archived R3 end round cannot be inserted.");

        record.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(record, validateTopology: true);
        var report = result.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(report.IsValid).IsTrue().Because(string.Join(" | ", report.Findings));
        await Assert.That(result.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(faces.SequenceEqual([new BrepFaceId(3)])).IsTrue();
        if (result.GetFace(faces[0]).ProceduralBlend is not { Definition: CircularRoundSurface3d } blend)
            throw new InvalidOperationException("The round must retain its circular rolling-ball definition after portable readback.");

        var normalized = BrepConverter.ToRecordWithRadialUses(source);
        await Assert.That(JsonSerializer.Serialize(record.Faces[2])).IsEqualTo(JsonSerializer.Serialize(normalized.Faces[2]));
        await Assert.That(JsonSerializer.Serialize(record.Edges[1])).IsEqualTo(JsonSerializer.Serialize(normalized.Edges[1]));
        foreach (var loop in normalized.Faces[2].Loops)
            await Assert.That(JsonSerializer.Serialize(record.Loops[loop])).IsEqualTo(JsonSerializer.Serialize(normalized.Loops[loop]));
        await Assert.That(JsonSerializer.Serialize(record.Edges[0].Curve)).IsEqualTo(JsonSerializer.Serialize(normalized.Edges[0].Curve));
        await Assert.That(record.Edges[0].Start > normalized.Edges[0].Start).IsTrue();
        await Assert.That(record.Edges[0].End).IsEqualTo(normalized.Edges[0].End);
        await Assert.That(result.GetRadialEdgeUses(new(0)).ToArray().SequenceEqual(source.GetRadialEdgeUses(new(0)).ToArray())).IsTrue();
        await Assert.That(result.GetRadialEdgeUses(new(1)).ToArray().SequenceEqual(source.GetRadialEdgeUses(new(1)).ToArray())).IsTrue();
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(before);

        using var rigInput = ReadPinnedFile(Fixture + ".json", "6A7F97294303DB9F6E1FD83EF74DCD7092BB4E360102C7847D06257B0E90F588", isText: true);
        using var rig = JsonDocument.Parse(rigInput);
        var measured = rig.RootElement.GetProperty("rig").GetProperty("measured");
        var counts = (measured.GetProperty("faces").GetInt32(), measured.GetProperty("edges").GetInt32(),
            measured.GetProperty("vertices").GetInt32());
        await Assert.That((record.Faces.Length, record.Edges.Length, record.Vertices.Length)).IsEqualTo(counts);
        await Assert.That(result.GetSurfaceArea(1e-8)).IsEqualTo(measured.GetProperty("area_mm2").GetDouble()).Within(.005);
        await Assert.That(result.GetVolume(1e-8)).IsEqualTo(measured.GetProperty("volume_mm3").GetDouble()).Within(.01);
        if (!source.TryTraceRollingBallSpine(SelectedRim, 3, out var spine))
            throw new InvalidOperationException("The archived R3 contact trace failed.");

        var roundId = faces[0];
        foreach (var id in new[] { SelectedRim, new BrepEdgeId(3) })
        {
            var edge = result.GetEdge(id);
            var uses = result.GetRadialEdgeUses(id).ToArray();
            await Assert.That(uses.Length).IsEqualTo(2);
            var roundUse = uses.Single(use => use.Face == roundId);
            var sourceUse = uses.Single(use => use.Face != roundId);
            await Assert.That(sourceUse.Face == Wall || sourceUse.Face == Cap).IsTrue();
            await Assert.That(edge.StartVertex).IsEqualTo(edge.EndVertex);
            var roundFace = result.GetFace(roundId);
            var trim = result.GetLoopTrim(new(roundId, false), roundFace.Loops[roundUse.LoopIndex], roundUse.TrimIndex);
            var selected = source.GetEdge(SelectedRim).Interval;
            for (var i = 0; i < 8; i++)
            {
                var parameter = edge.Interval.Evaluate((i + .5) / 8);
                var sourceParameter = parameter < selected.Max ? parameter : parameter - selected.Length;
                if (!spine.TryEvaluate(sourceParameter, out var ball) ||
                    !result.TryGetEdgeUseFaceFrame(sourceUse, parameter, MaterialSide(result, sourceUse.Face), out var adjacent))
                    throw new InvalidOperationException("A picked station must have a regular material contact.");
                var uv = trim.ParameterCurve.Evaluate(parameter);
                var (point, du, dv) = blend.EvaluateWithDerivatives(uv.X, uv.Y);
                if (!du.Cross(dv).TryGetLengthAndDirection(out _, out var normal))
                    throw new InvalidOperationException("The procedural round must have a normal at the rail.");
                if (MaterialSide(result, roundId).IsReversed)
                    normal = new(-normal.X, -normal.Y, -normal.Z);
                var expected = sourceUse.Face == spine.FirstFace ? ball.FirstContact : ball.SecondContact;
                await Assert.That(Distance(point, expected)).IsLessThan(1e-6);
                await Assert.That(Distance(point, ball.Center)).IsEqualTo(3d).Within(1e-6);
                await Assert.That(normal.Dot(adjacent.Normal.Direction) - adjacent.Normal.ErrorBound).IsGreaterThan(.9999);
            }
        }
    }

    /// <summary>Refuses a seam without a crease and a radius that cannot fit inside the inlet rim.</summary>
    [Test]
    [Arguments(0, 3d)]
    [Arguments(2, 20d)]
    public async Task Should_refuse_ineligible_bent_tube_rim_requests_atomically(int edge, double radius)
    {
        var source = ReadSource();
        var before = JsonSerializer.Serialize(source);
        var accepted = BrepOperations.TryRoundSelectedEdges(source, [new(new(edge), radius)], out var result, out var faces);
        await Assert.That(accepted).IsFalse();
        await Assert.That(result is null && faces.IsEmpty).IsTrue();
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(before);
    }

    private static BrepFaceUse MaterialSide(Brep body, BrepFaceId face)
    {
        foreach (var shell in body.Shells)
        {
            var region = body.GetRegion(shell.Region);
            if (region.IsVoid || region.IsExterior)
                continue;
            foreach (var side in shell.Faces)
                if (side.Face == face)
                    return side;
        }
        throw new InvalidOperationException("The face must belong to the material boundary.");
    }

    private static double Distance(Point3d a, Point3d b) => double.Hypot(double.Hypot(a.X - b.X, a.Y - b.Y), a.Z - b.Z);

    private static BrepRecord ReadSource()
    {
        using var input = ReadPinnedFile(Fixture + ".bodies.json.gz", "A6EB0377B5492DAF37DC87C2B4580EAF728A2A61D734B7DE5EF76A650CEAD12E");
        using var gzip = new GZipStream(input, CompressionMode.Decompress);
        using var json = JsonDocument.Parse(gzip);
        return BrepConverter.FromSolidCoreRecord(json.RootElement.GetProperty("b2"));
    }

    private static MemoryStream ReadPinnedFile(string file, string hash, bool isText = false)
    {
        var bytes = File.ReadAllBytes(Path.Combine(AppContext.BaseDirectory, "Reference", file));
        var actualHash = isText ? TextFixture.ComputeSha256(bytes) : System.Convert.ToHexString(SHA256.HashData(bytes));
        if (actualHash != hash)
            throw new InvalidOperationException("The archived bent-tube fixture changed.");
        return new MemoryStream(bytes, writable: false);
    }
}
