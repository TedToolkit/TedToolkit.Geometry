// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class InnerLPrismRoundTests
{
    private const int Guide = 7;
    private const double Reach = 1e-7;

    /// <summary>Verifies the native R3 material addition and retention of the four shortened cap-edge clocks.</summary>
    [Test]
    public async Task Should_insert_the_inner_round_without_rekeying_retained_cap_edges()
    {
        var source = await ReadStock();
        var original = BrepConverter.ToKernel(source, validateTopology: true);
        var normalized = BrepConverter.ToRecordWithRadialUses(original);
        var snapshot = JsonSerializer.Serialize(source);
        var native = await Read("every-l-bracket-both-bends-r3-r8-concentric", "b17",
            "C90AF4635E9F1A4A8BAAF2DABD3DCF9EA04CD7EB85B3B33A41E810F2F6D88554");
        var expected = BrepConverter.ToKernel(native, validateTopology: true);
        await Assert.That(original.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(expected.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        var guide = original.GetEdge(new(Guide));
        await Assert.That(guide.Curve.Evaluate(guide.Interval.Midpoint).OffsetFrom(new(5, 10, 5)).Length).IsLessThan(Reach);
        var addedPoint = new Point3d(5.25, 6.75, 5.25);
        var outsidePoint = new Point3d(6, 6.75, 6);
        await Assert.That(IsInside(original, addedPoint)).IsFalse();
        await Assert.That(IsInside(expected, addedPoint)).IsTrue();

        var accepted = BrepOperations.TryRoundSelectedEdges(source, [new(new(Guide), 3)], out var result, out var made);
        await Assert.That(accepted).IsTrue();
        await Assert.That(made.Length).IsEqualTo(1);
        var portable = result!;
        portable.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(portable, validateTopology: true);
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((9, 21, 14));
        await Assert.That(body.Tolerance).IsEqualTo(original.Tolerance);
        var volume = body.GetVolume(1e-8);
        var area = body.GetSurfaceArea(1e-8);
        var addedSection = 9 * (1 - Math.PI / 4);
        await Assert.That(volume).IsEqualTo(expected.GetVolume(1e-8)).Within(1e-5);
        await Assert.That(area).IsEqualTo(expected.GetSurfaceArea(1e-8)).Within(1e-5);
        await Assert.That(volume).IsEqualTo(7500 + 20 * addedSection).Within(1e-5);
        await Assert.That(area).IsEqualTo(2 * (375 + addedSection) + 20 * (154 + 1.5 * Math.PI)).Within(1e-5);
        await Assert.That(IsInside(body, addedPoint)).IsTrue();
        await Assert.That(IsInside(body, outsidePoint)).IsFalse();

        var cylinder = (CylinderFaceLabel)body.GetFace(made[0]).SurfaceLabel!;
        await Assert.That(cylinder.Radius).IsEqualTo(3).Within(Reach);
        await Assert.That(cylinder.Frame.Origin.X).IsEqualTo(8).Within(Reach);
        await Assert.That(cylinder.Frame.Origin.Z).IsEqualTo(8).Within(Reach);
        await Assert.That(Math.Abs(cylinder.Frame.ZAxis.Y)).IsEqualTo(1).Within(Reach);
        await Assert.That(HasBothTangentRails(body, made[0])).IsTrue();

        var shortened = new Dictionary<int, (double A, double B)> { [8] = (.2, 1), [9] = (0, .8), [13] = (.2, 1), [16] = (.2, 1) };
        for (var i = 0; i < original.Faces.Length; i++)
            await Assert.That(JsonSerializer.Serialize(portable.Faces[i])).IsEqualTo(JsonSerializer.Serialize(normalized.Faces[i]));
        for (var i = 0; i < original.Vertices.Length; i++)
            if (i != guide.StartVertex!.Value.Index && i != guide.EndVertex!.Value.Index)
                await Assert.That(portable.Vertices[i]).IsEqualTo(normalized.Vertices[i]);
        for (var i = 0; i < original.Edges.Length; i++)
        {
            if (i == Guide)
                continue;
            var before = normalized.Edges[i];
            var after = portable.Edges[i];
            if (shortened.TryGetValue(i, out var window))
            {
                await Assert.That(after.Start).IsEqualTo(window.A).Within(1e-12);
                await Assert.That(after.End).IsEqualTo(window.B).Within(1e-12);
                await Assert.That(after.NativeCarrier!.Kind).IsEqualTo(NativeEdgeCarrierKind.BareLine);
                await Assert.That(after.NativeCarrier!.BareLineBasis).IsEqualTo(before.NativeCarrier!.BareLineBasis);
                await Assert.That(after.Tolerance).IsEqualTo(before.Tolerance);
                await Assert.That(body.TryBoundEdgeTrimGap(new(i), Reach, out _)).IsTrue();
            }
            else
            {
                // A cap insertion changes later trim indices. The surviving owners, senses and authored forms stay fixed.
                await Assert.That(JsonSerializer.Serialize(after with { Uses = null }))
                    .IsEqualTo(JsonSerializer.Serialize(before with { Uses = null }));
            }
            await Assert.That(SameRetainedUses(original, body, portable, new(i), shortened.ContainsKey(i))).IsTrue();
        }
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(snapshot);
    }

    /// <summary>Reports the original support and first rail contact when the native R36 round exceeds both exposed legs.</summary>
    [Test]
    public async Task Should_refuse_an_inner_round_that_reaches_the_far_faces()
    {
        var source = await ReadStock();
        var snapshot = JsonSerializer.Serialize(source);
        var accepted = BrepOperations.TryRoundSelectedEdgesWithRefusal(source, [new(new(Guide), 36)],
            out var result, out var made, out var refusal);
        await Assert.That(accepted).IsFalse();
        await Assert.That(result).IsNull();
        await Assert.That(made.IsEmpty).IsTrue();
        var detail = (BrepSelectedRoundRefusal.ConcavePrismRailLeavesFace)refusal!;
        await Assert.That(detail.Edge).IsEqualTo(new BrepEdgeId(Guide));
        await Assert.That(detail.Support).IsEqualTo(new BrepFaceId(2));
        await Assert.That(detail.EdgeMidpoint).IsEqualTo(new Coordinate3(5, 10, 5));
        await Assert.That(detail.ContactRadius).IsEqualTo(35d);
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(snapshot);
    }

    /// <summary>Declines the rail-leaves-face diagnosis when the radius exceeds contact by one representable step.</summary>
    [Test]
    public async Task Should_keep_a_roundoff_scale_rail_contact_out_of_the_refusal()
    {
        var source = await ReadStock();
        var snapshot = JsonSerializer.Serialize(source);
        _ = BrepOperations.TryRoundSelectedEdgesWithRefusal(source, [new(new(Guide), Math.BitIncrement(35d))],
            out _, out _, out var refusal);
        await Assert.That(refusal is BrepSelectedRoundRefusal.ConcavePrismRailLeavesFace).IsFalse();
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(snapshot);
    }

    private static bool SameRetainedUses(Brep source, Brep moved, BrepRecord portable, BrepEdgeId edge, bool shortened)
    {
        var from = source.GetRadialEdgeUses(edge).ToArray();
        var to = moved.GetRadialEdgeUses(edge).ToArray();
        if (from.Length != 2 || to.Length != 2)
            return false;
        foreach (var old in from)
        {
            if (to.Where(use => use.Face == old.Face && use.IsUpper == old.IsUpper).ToArray() is not [var kept])
                return false;
            var before = source.GetLoop(source.GetFace(old.Face).Loops[old.LoopIndex]).GetTrim(old.TrimIndex);
            var after = moved.GetLoop(moved.GetFace(kept.Face).Loops[kept.LoopIndex]).GetTrim(kept.TrimIndex);
            var clock = moved.GetEdge(edge).Interval;
            if (before.IsReversed != after.IsReversed || after.ParameterCurve.DomainStart != clock.Min ||
                after.ParameterCurve.DomainEnd != clock.Max)
                return false;
            if (shortened)
            {
                var face = portable.Faces[kept.Face.Index];
                var trim = portable.Loops[face.Loops[kept.LoopIndex]].Trims[kept.TrimIndex];
                if (before.UvCurve is not BSplineCurve2d || after.UvCurve is not BSplineCurve2d ||
                    trim.ParameterCurve is not SplineCurve2dRecord held ||
                    held.GetParameterDomain() != new TrimIntervalRecord(clock.Min, clock.Max))
                    return false;
            }
            foreach (var sample in new[] { 0d, .17, .39, .73, 1d })
            {
                var parameter = clock.Evaluate(sample);
                var distance = before.ParameterCurve.Evaluate(parameter).OffsetFrom(after.ParameterCurve.Evaluate(parameter)).Length;
                if (!(distance <= (shortened ? Reach : 0)))
                    return false;
            }
        }
        return true;
    }

    private static bool HasBothTangentRails(Brep body, BrepFaceId round)
    {
        var material = body.Shells.ToArray().Single(shell => body.GetRegion(shell.Region) is { IsExterior: false, IsVoid: false });
        var sides = material.Faces.ToArray().ToDictionary(side => side.Face);
        var rails = 0;
        foreach (var id in body.GetFaceEdgeIds(round))
        {
            var edge = body.GetEdge(id);
            if (Math.Abs(edge.Curve.Evaluate(edge.Interval.Max).Y - edge.Curve.Evaluate(edge.Interval.Min).Y) < Reach)
                continue;
            rails++;
            if (body.GetRadialEdgeUses(id) is not [var a, var b] || !body.TryBoundEdgeTrimGap(id, Reach, out _))
                return false;
            foreach (var sample in new[] { .1, .5, .9 })
            {
                var parameter = edge.Interval.Evaluate(sample);
                if (!body.TryGetEdgeUseFaceFrame(a, parameter, sides[a.Face], out var first) ||
                    !body.TryGetEdgeUseFaceFrame(b, parameter, sides[b.Face], out var last) ||
                    first.Normal.Direction.Dot(last.Normal.Direction) < 1 - 1e-10)
                    return false;
            }
        }
        return rails == 2;
    }

    private static bool IsInside(Brep body, Point3d point) => body.ClassifyPoint(point, includeBoundary: false).Region is { } id &&
        body.GetRegion(id) is { IsExterior: false, IsVoid: false };

    private static Task<BrepRecord> ReadStock() => Read("every-l-bracket-inside-bend-r3", "b12",
        "6432D8535BDBCB04587289BE815A63F338046AF97A2EDF727DC1144FB2D8AD6F");

    private static async Task<BrepRecord> Read(string archive, string key, string sha)
    {
        var bytes = await File.ReadAllBytesAsync(Path.Combine(AppContext.BaseDirectory, "Reference", archive + ".bodies.json.gz"));
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(bytes))).IsEqualTo(sha);
        using var memory = new MemoryStream(bytes);
        using var gzip = new GZipStream(memory, CompressionMode.Decompress);
        using var json = await JsonDocument.ParseAsync(gzip);
        var record = BrepConverter.FromSolidCoreRecord(json.RootElement.GetProperty(key));
        record.ValidateTopology(requireMatchingTrimParameters: true);
        return record;
    }
}
