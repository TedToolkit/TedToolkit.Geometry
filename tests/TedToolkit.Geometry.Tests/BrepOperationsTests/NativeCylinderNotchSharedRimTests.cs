// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the common floor arc in the 200/305 degree rows of SolidCore #21416.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class NativeCylinderNotchSharedRimTests
{
    [Test]
    [Arguments(200d, 1d, false)]
    [Arguments(200d, -1d, false)]
    [Arguments(200d, 1d, true)]
    [Arguments(200d, -1d, true)]
    [Arguments(305d, 1d, false)]
    [Arguments(305d, -1d, false)]
    [Arguments(305d, 1d, true)]
    [Arguments(305d, -1d, true)]
    public async Task Should_clip_both_ends_of_the_one_original_cylindrical_floor_arc(double degrees, double sign, bool chamfer)
    {
        var (source, input, guide) = Stock(degrees, sign);
        var snapshot = JsonSerializer.Serialize(input);
        var floor = new BrepFaceId(4);
        var cylinder = new BrepFaceId(2);
        var rim = new BrepEdgeId(6);
        var seam = new BrepEdgeId(4);
        await Assert.That((source.Faces.Length, source.Edges.Length, source.Vertices.Length, source.Loops.Length)).IsEqualTo((5, 9, 6, 5));
        await Assert.That(source.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(source.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(source.GetFaceEdgeIds(floor).ToHashSet().SetEquals([guide, rim])).IsTrue();

        var basis = source.GetEdge(rim);
        var originalGuide = source.GetEdge(guide);
        await Assert.That(new HashSet<BrepVertexId?> { basis.StartVertex, basis.EndVertex }
            .SetEquals([originalGuide.StartVertex, originalGuide.EndVertex])).IsTrue();
        await Assert.That(ExactRoundBuilder.TryInsertSharedRimCylinderNotchBlend(source, guide, 1, chamfer, 1e-8,
            default, out var internalResult, out var internalFace)).IsTrue();
        var kernelAccepted = chamfer
            ? ExactRoundBuilder.TryInsertOpenChamfer(source, guide, 1, out var kernel, out var face)
            : ExactRoundBuilder.TryInsertOpenRound(source, guide, 1, out kernel, out face);
        await Assert.That(kernelAccepted).IsTrue();
        await Assert.That(face).IsEqualTo(internalFace);
        var portable = TryPortable(input, guide, chamfer);
        await Assert.That(portable.Succeeded).IsTrue();
        await Assert.That(portable.Faces.SequenceEqual([face])).IsTrue();
        await Assert.That(portable.Refusal).IsNull();
        if (internalResult is null || kernel is null || portable.Result is null)
            throw new InvalidOperationException("Both ordinary entry points must close on the original shared rim.");
        var json = JsonSerializer.Serialize(portable.Result);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(kernel))).IsEqualTo(json);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(internalResult))).IsEqualTo(json);
        if (chamfer)
        {
            await Assert.That(BrepOperations.TryBlendRunOut(input, [guide], BrepBlendRunOutKind.Chamfer, [1d],
                out var runOut, out var runOutFaces)).IsTrue();
            await Assert.That(runOutFaces.SequenceEqual([face])).IsTrue();
            await Assert.That(JsonSerializer.Serialize(runOut)).IsEqualTo(json);
        }
        var row = JsonSerializer.Deserialize<BrepRecord>(json) ?? throw new InvalidOperationException("The result must survive strict exchange.");
        var body = Strict(row);
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length, body.Loops.Length)).IsEqualTo((6, 12, 8, 6));
        var expected = chamfer ? 8308.30452448294 : 8303.852506129;
        await Assert.That(Math.Abs(body.GetVolume(1e-9) - expected) / expected).IsLessThan(1e-10);
        var gained = new Point3d(0, sign * 5.1, 26.1);
        await Assert.That(IsMaterial(source, gained)).IsFalse();
        await Assert.That(IsMaterial(body, gained)).IsTrue();
        await Assert.That(IsMaterial(body, new(0, sign * 6.1, 27.1))).IsFalse();

        var clipped = body.GetEdge(rim);
        await Assert.That(body.GetFaceEdgeIds(floor).ToHashSet().SetEquals([guide, rim])).IsTrue();
        await Assert.That((clipped.StartVertex, clipped.EndVertex)).IsEqualTo((basis.StartVertex, basis.EndVertex));
        await Assert.That(basis.Interval.Min < clipped.Interval.Min && clipped.Interval.Max < basis.Interval.Max).IsTrue();
        var a = clipped.Curve.Evaluate(clipped.Interval.Min);
        var b = clipped.Curve.Evaluate(clipped.Interval.Max);
        await Assert.That(a.Y).IsEqualTo(sign * 6).Within(1e-12);
        await Assert.That(b.Y).IsEqualTo(sign * 6).Within(1e-12);
        await Assert.That(a.Z).IsEqualTo(26d).Within(1e-12);
        await Assert.That(b.Z).IsEqualTo(26d).Within(1e-12);
        await Assert.That(Math.Sign(a.X)).IsEqualTo(-Math.Sign(b.X));
        await Assert.That(Math.Abs(a.X)).IsEqualTo(Math.Sqrt(9.5 * 9.5 - 36)).Within(1e-12);
        await Assert.That(Math.Abs(b.X)).IsEqualTo(Math.Sqrt(9.5 * 9.5 - 36)).Within(1e-12);

        foreach (var id in new[] { seam, new BrepEdgeId(5), rim, new BrepEdgeId(7) })
        {
            var before = input.Edges[id.Index];
            var after = row.Edges[id.Index];
            await Assert.That(JsonSerializer.Serialize(after.Curve)).IsEqualTo(JsonSerializer.Serialize(before.Curve));
            var oldUses = before.Uses ?? throw new InvalidOperationException("Both original owner occurrences are required.");
            var newUses = after.Uses ?? throw new InvalidOperationException("Both original owner occurrences must be retained.");
            await Assert.That(newUses.Length).IsEqualTo(2);
            foreach (var use in oldUses)
            {
                var mapped = newUses.Single(item => item.Face == use.Face && item.LoopIndex == use.LoopIndex && item.IsUpper == use.IsUpper);
                var oldTrim = Trim(input, use);
                var keptTrim = Trim(row, mapped);
                await Assert.That(JsonSerializer.Serialize(keptTrim.ParameterCurve)).IsEqualTo(JsonSerializer.Serialize(oldTrim.ParameterCurve));
                if (id == seam)
                    await Assert.That(JsonSerializer.Serialize(keptTrim)).IsEqualTo(JsonSerializer.Serialize(oldTrim));
                else
                    await Assert.That(keptTrim.ParameterInterval).IsEqualTo((TrimIntervalRecord?)new TrimIntervalRecord(after.Start, after.End));
            }
        }
        await Assert.That(body.GetEdge(seam).Interval).IsEqualTo(source.GetEdge(seam).Interval);
        foreach (var id in new[] { 0, 1, cylinder.Index, floor.Index })
            await Assert.That(JsonSerializer.Serialize(row.Faces[id])).IsEqualTo(JsonSerializer.Serialize(input.Faces[id]));
        foreach (var cap in new[] { 0, 1 })
            foreach (var loop in input.Faces[cap].Loops)
                await Assert.That(JsonSerializer.Serialize(row.Loops[loop])).IsEqualTo(JsonSerializer.Serialize(input.Loops[loop]));

        var ribs = body.GetFaceEdgeIds(face).Intersect(body.GetFaceEdgeIds(cylinder)).ToArray();
        await Assert.That(ribs.Length).IsEqualTo(2);
        foreach (var id in ribs)
        {
            var edge = body.GetEdge(id);
            foreach (var use in body.GetRadialEdgeUses(id).ToArray())
            {
                var owner = body.GetFace(use.Face);
                var curve = body.GetLoop(owner.Loops[use.LoopIndex]).GetTrim(use.TrimIndex).ParameterCurve ??
                    throw new InvalidOperationException("A rib must retain both originally fitted UV curves.");
                var proved = CurveGapQueries.TryBoundLiftGapInDomain(edge.Curve, curve, owner.Surface,
                    owner.ModeledDomain ?? owner.Surface.ActiveSurfaceBounds, edge.Interval, 1e-8, default, out var bound,
                    allowPolynomialTaylor: true, usePolynomialPieces: true);
                await Assert.That(proved && bound <= 1e-8).IsTrue();
            }
        }
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(source))).IsEqualTo(snapshot);
    }

    [Test]
    [Arguments(120d, 1d, 1d)]
    [Arguments(35.13, -1d, 1d)]
    [Arguments(305d, -1d, 10d)]
    public async Task Should_require_one_shared_rim_and_two_distinct_reachable_contacts(double degrees, double sign, double size)
    {
        var (source, input, guide) = Stock(degrees, sign);
        var snapshot = JsonSerializer.Serialize(input);
        foreach (var chamfer in new[] { false, true })
        {
            await Assert.That(ExactRoundBuilder.TryInsertSharedRimCylinderNotchBlend(source, guide, size, chamfer, 1e-8,
                default, out var result, out var face)).IsFalse();
            await Assert.That(result).IsNull();
            await Assert.That(face).IsEqualTo(default(BrepFaceId));
            if (size == 1)
                continue;
            var kernelAccepted = chamfer
                ? ExactRoundBuilder.TryInsertOpenChamfer(source, guide, size, out var kernel, out _)
                : ExactRoundBuilder.TryInsertOpenRound(source, guide, size, out kernel, out _);
            await Assert.That(kernelAccepted).IsFalse();
            await Assert.That(kernel).IsNull();
            var portable = TryPortable(input, guide, chamfer, size);
            await Assert.That(portable.Succeeded).IsFalse();
            await Assert.That(portable.Result).IsNull();
            await Assert.That(portable.Faces.Length).IsEqualTo(0);
        }
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(snapshot);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(source))).IsEqualTo(snapshot);
    }

    private static (bool Succeeded, BrepRecord? Result, BrepFaceId[] Faces, object? Refusal) TryPortable(BrepRecord input,
        BrepEdgeId guide, bool chamfer, double size = 1)
    {
        if (chamfer)
        {
            var accepted = BrepOperations.TryChamferOpenEdge(input, guide, size, out var result, out var face, out var refusal);
            return (accepted, result, accepted ? [face] : [], refusal);
        }
        var rounded = BrepOperations.TryRoundSelectedEdgesWithRefusal(input, [new(guide, size)], out var record,
            out var faces, out var reason);
        return (rounded, record, faces.ToArray(), reason);
    }

    private static (Brep Body, BrepRecord Record, BrepEdgeId Guide) Stock(double degrees, double sign)
    {
        var phase = sign * degrees * Math.PI / 180;
        var profile = new CircularArc3d(new Circle3d(Frame3d.Identity, 9.5), phase, phase + Math.Tau);
        var cylinder = BrepPrimitives.CreateExtrusion([profile], new(0, 0, 1), 30);
        var notch = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(-10, sign > 0 ? 5 : -13, 26)), 20, 8, 6);
        var record = BrepOperations.Boolean(BrepConverter.ToRecordWithRadialUses(cylinder), BrepConverter.ToRecordWithRadialUses(notch),
            BrepBooleanOperation.Difference) ?? throw new InvalidOperationException("The original notch must subtract normally.");
        var body = Strict(record);
        var guide = body.ClosestEdgeTo(new(0, sign * 5, 26))?.Edge ??
            throw new InvalidOperationException("The original notch guide must remain selectable.");
        return (body, record, guide);
    }

    private static Brep Strict(BrepRecord record)
    {
        BrepConverter.ValidateRecord(record);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        return BrepConverter.ToKernel(record, validateTopology: true);
    }

    private static bool IsMaterial(Brep body, Point3d point) =>
        body.ClassifyPoint(point, includeBoundary: false).Region is { } region && !body.GetRegion(region).IsVoid;

    private static TrimRecord Trim(BrepRecord record, EdgeUseReferenceRecord use) =>
        record.Loops[record.Faces[use.Face].Loops[use.LoopIndex]].Trims[use.TrimIndex];
}
