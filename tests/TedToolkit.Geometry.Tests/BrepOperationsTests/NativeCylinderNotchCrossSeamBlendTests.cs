// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the crossing rows of blend.rs::a_notch_s_round_and_chamfer_end_across_the_cylinder_s_seam.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class NativeCylinderNotchCrossSeamBlendTests
{
    [Test]
    [Arguments(31.9, 1d, false)]
    [Arguments(31.9, -1d, false)]
    [Arguments(31.9, 1d, true)]
    [Arguments(31.9, -1d, true)]
    [Arguments(32.5, 1d, false)]
    [Arguments(32.5, -1d, false)]
    [Arguments(32.5, 1d, true)]
    [Arguments(32.5, -1d, true)]
    [Arguments(35.13, 1d, false)]
    [Arguments(35.13, -1d, false)]
    [Arguments(35.13, 1d, true)]
    [Arguments(35.13, -1d, true)]
    [Arguments(38.5, 1d, false)]
    [Arguments(38.5, -1d, false)]
    [Arguments(38.5, 1d, true)]
    [Arguments(38.5, -1d, true)]
    [Arguments(39d, 1d, false)]
    [Arguments(39d, -1d, false)]
    [Arguments(39d, 1d, true)]
    [Arguments(39d, -1d, true)]
    public async Task Should_close_the_crossed_cylinder_notch_without_rephasing_its_original_seam(double degrees, double sign, bool chamfer)
    {
        var (source, input, guide) = Stock(degrees, sign);
        var snapshot = JsonSerializer.Serialize(input);
        await Assert.That(ExactRoundBuilder.TryInsertCrossedCylinderNotchBlend(source, guide, 1, chamfer, 1e-8,
            default, out var closed, out var internalFace)).IsTrue();
        var accepted = chamfer
            ? ExactRoundBuilder.TryInsertOpenChamfer(source, guide, 1, out var kernel, out var made)
            : ExactRoundBuilder.TryInsertOpenRound(source, guide, 1, out kernel, out made);
        await Assert.That(accepted).IsTrue();
        await Assert.That(made.Index).IsEqualTo(5);
        await Assert.That(made).IsEqualTo(internalFace);
        var portable = TryPortable(input, guide, 1, chamfer);
        await Assert.That(portable.Succeeded).IsTrue();
        await Assert.That(portable.Faces.SequenceEqual([made])).IsTrue();
        await Assert.That(portable.Refusal).IsNull();
        if (closed is null || kernel is null || portable.Result is null)
            throw new InvalidOperationException("Both ordinary entry points must close the original solid.");
        var json = JsonSerializer.Serialize(portable.Result);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(closed))).IsEqualTo(json);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(kernel))).IsEqualTo(json);
        if (chamfer)
        {
            await Assert.That(BrepOperations.TryBlendRunOut(input, [guide], BrepBlendRunOutKind.Chamfer, [1d],
                out var runOut, out var runOutFaces)).IsTrue();
            await Assert.That(runOutFaces.SequenceEqual([made])).IsTrue();
            await Assert.That(JsonSerializer.Serialize(runOut)).IsEqualTo(json);
        }
        var record = JsonSerializer.Deserialize<BrepRecord>(json) ?? throw new InvalidOperationException("The edited solid must survive exchange.");
        var rounded = Strict(record);
        await Assert.That(rounded.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(rounded.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(rounded.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((rounded.Faces.Length, rounded.Edges.Length, rounded.Vertices.Length, rounded.Loops.Length)).IsEqualTo((6, 12, 8, 6));
        var expected = chamfer ? 8308.30452448294 : 8303.852506129;
        await Assert.That(Math.Abs(rounded.GetVolume(1e-9) - expected) / expected).IsLessThan(1e-10);
        var added = new Point3d(0, sign * 5.1, 26.1);
        await Assert.That(IsMaterial(source, added)).IsFalse();
        await Assert.That(IsMaterial(rounded, added)).IsTrue();
        await Assert.That(IsMaterial(rounded, new(0, sign * 6.1, 27.1))).IsFalse();

        for (var i = 0; i < input.Faces.Length; i++)
            await Assert.That(JsonSerializer.Serialize(record.Faces[i])).IsEqualTo(JsonSerializer.Serialize(input.Faces[i]));
        foreach (var cap in new[] { 0, 1 })
            foreach (var loop in input.Faces[cap].Loops)
                await Assert.That(JsonSerializer.Serialize(record.Loops[loop])).IsEqualTo(JsonSerializer.Serialize(input.Loops[loop]));

        var cylinder = new BrepFaceId(2);
        var seam = new BrepEdgeId(4);
        var retainedRim = new BrepEdgeId(sign > 0 ? 3 : 5);
        var retiredRim = new BrepEdgeId(sign > 0 ? 5 : 3);
        var originalSeam = source.GetEdge(seam);
        var newSeam = rounded.GetEdge(seam);
        var oldTip = originalSeam.Curve.Evaluate(originalSeam.Interval.Max);
        var sectionOffset = Math.Abs(oldTip.Y) - 5;
        var seamHeight = chamfer ? 27 - sectionOffset : 27 - Math.Sqrt(1 - (1 - sectionOffset) * (1 - sectionOffset));
        await Assert.That(newSeam.Interval.Min).IsEqualTo(originalSeam.Interval.Min);
        await Assert.That(newSeam.Interval.Max > originalSeam.Interval.Max && newSeam.Interval.Max < originalSeam.Curve.DomainEnd).IsTrue();
        await Assert.That((newSeam.StartVertex, newSeam.EndVertex)).IsEqualTo((originalSeam.StartVertex, originalSeam.EndVertex));
        var seamVertex = newSeam.EndVertex ?? throw new InvalidOperationException("The original seam tip must meet the new ribs.");
        var meeting = rounded.GetVertex(seamVertex).Point;
        await Assert.That(meeting).IsEqualTo(originalSeam.Curve.Evaluate(newSeam.Interval.Max));
        await Assert.That(meeting.Z).IsEqualTo(seamHeight).Within(1e-12);

        foreach (var id in new[] { seam, retainedRim, new BrepEdgeId(6), new BrepEdgeId(7) })
        {
            var previous = input.Edges[id.Index];
            var edited = record.Edges[id.Index];
            await Assert.That(JsonSerializer.Serialize(edited.Curve)).IsEqualTo(JsonSerializer.Serialize(previous.Curve));
            var oldUses = previous.Uses ?? throw new InvalidOperationException("The original carrier needs both authored uses.");
            var editedUses = edited.Uses ?? throw new InvalidOperationException("Both occurrences of the held carrier must survive.");
            await Assert.That(editedUses.Length).IsEqualTo(2);
            foreach (var use in oldUses)
            {
                var mapped = editedUses.Single(item => item.Face == use.Face && item.LoopIndex == use.LoopIndex && item.IsUpper == use.IsUpper);
                var trim = ReadTrim(record, mapped);
                await Assert.That(JsonSerializer.Serialize(trim.ParameterCurve)).IsEqualTo(JsonSerializer.Serialize(ReadTrim(input, use).ParameterCurve));
                await Assert.That(trim.ParameterInterval).IsEqualTo((TrimIntervalRecord?)new TrimIntervalRecord(edited.Start, edited.End));
            }
        }
        var held = rounded.GetEdge(retainedRim).Interval;
        var originalHeld = source.GetEdge(retainedRim).Interval;
        await Assert.That(held.Min > originalHeld.Min && held.Max < originalHeld.Max).IsTrue();
        var ribs = rounded.GetFaceEdgeIds(made).Intersect(rounded.GetFaceEdgeIds(cylinder)).ToArray();
        await Assert.That(ribs.Length).IsEqualTo(3);
        await Assert.That(ribs.Contains(retiredRim)).IsTrue();
        await Assert.That(ribs.Count(id => rounded.GetEdge(id).StartVertex == seamVertex || rounded.GetEdge(id).EndVertex == seamVertex)).IsEqualTo(2);
        foreach (var id in ribs)
        {
            var edge = rounded.GetEdge(id);
            foreach (var use in rounded.GetRadialEdgeUses(id).ToArray())
            {
                var owner = rounded.GetFace(use.Face);
                var trim = rounded.GetLoop(owner.Loops[use.LoopIndex]).GetTrim(use.TrimIndex).ParameterCurve ??
                    throw new InvalidOperationException("Both rib trims must be authored.");
                var bounded = CurveGapQueries.TryBoundLiftGapInDomain(edge.Curve, trim, owner.Surface,
                    owner.ModeledDomain ?? owner.Surface.ActiveSurfaceBounds, edge.Interval, 1e-8, default, out var gap,
                    allowPolynomialTaylor: true, usePolynomialPieces: true);
                await Assert.That(bounded && gap <= 1e-8).IsTrue();
            }
        }
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(source))).IsEqualTo(snapshot);
    }

    [Test]
    [Arguments(1d)]
    [Arguments(-1d)]
    public async Task Should_keep_the_ordinary_mirrored_notch_when_no_rib_reaches_the_seam(double sign)
    {
        var (source, input, guide) = Stock(120, sign);
        var snapshot = JsonSerializer.Serialize(input);
        foreach (var chamfer in new[] { false, true })
        {
            await Assert.That(ExactRoundBuilder.TryInsertCrossedCylinderNotchBlend(source, guide, 1, chamfer, 1e-8,
                default, out var crossing, out _)).IsFalse();
            await Assert.That(crossing).IsNull();
            var accepted = chamfer
                ? ExactRoundBuilder.TryInsertOpenChamfer(source, guide, 1, out var kernel, out var made)
                : ExactRoundBuilder.TryInsertOpenRound(source, guide, 1, out kernel, out made);
            await Assert.That(accepted).IsTrue();
            var portable = TryPortable(input, guide, 1, chamfer);
            await Assert.That(portable.Succeeded).IsTrue();
            await Assert.That(portable.Faces.SequenceEqual([made])).IsTrue();
            if (kernel is null || portable.Result is null)
                throw new InvalidOperationException("The existing seam-away operation must still close.");
            await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(kernel)))
                .IsEqualTo(JsonSerializer.Serialize(portable.Result));
            await Assert.That(JsonSerializer.Serialize(portable.Result.Edges[4])).IsEqualTo(JsonSerializer.Serialize(input.Edges[4]));
            await Assert.That(Strict(portable.Result).CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        }
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(source))).IsEqualTo(snapshot);
    }

    [Test]
    [Arguments(1d)]
    [Arguments(-1d)]
    public async Task Should_refuse_an_oversized_mirrored_crossing_without_publishing_a_partial_result(double sign)
    {
        var (source, input, guide) = Stock(35.13, sign);
        var snapshot = JsonSerializer.Serialize(input);
        foreach (var chamfer in new[] { false, true })
        {
            await Assert.That(ExactRoundBuilder.TryInsertCrossedCylinderNotchBlend(source, guide, 10, chamfer, 1e-8,
                default, out var crossing, out _)).IsFalse();
            await Assert.That(crossing).IsNull();
            var accepted = chamfer
                ? ExactRoundBuilder.TryInsertOpenChamfer(source, guide, 10, out var kernel, out _)
                : ExactRoundBuilder.TryInsertOpenRound(source, guide, 10, out kernel, out _);
            await Assert.That(accepted).IsFalse();
            await Assert.That(kernel).IsNull();
            var portable = TryPortable(input, guide, 10, chamfer);
            await Assert.That(portable.Succeeded).IsFalse();
            await Assert.That(portable.Result).IsNull();
            await Assert.That(portable.Faces.Length).IsEqualTo(0);
        }
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(snapshot);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(source))).IsEqualTo(snapshot);
    }

    private static (bool Succeeded, BrepRecord? Result, BrepFaceId[] Faces, object? Refusal) TryPortable(BrepRecord input,
        BrepEdgeId guide, double size, bool chamfer)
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

    private static (Brep Body, BrepRecord Input, BrepEdgeId Guide) Stock(double degrees, double sign)
    {
        var seam = sign * degrees * Math.PI / 180;
        var profile = new CircularArc3d(new Circle3d(Frame3d.Identity, 9.5), seam, seam + Math.Tau);
        var cylinder = BrepPrimitives.CreateExtrusion([profile], new(0, 0, 1), 30);
        var notch = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(-10, sign > 0 ? 5 : -13, 26)), 20, 8, 6);
        var input = BrepOperations.Boolean(BrepConverter.ToRecordWithRadialUses(cylinder), BrepConverter.ToRecordWithRadialUses(notch),
            BrepBooleanOperation.Difference) ?? throw new InvalidOperationException("The original native notch must subtract normally.");
        var body = Strict(input);
        var guide = body.ClosestEdgeTo(new(0, sign * 5, 26))?.Edge ??
            throw new InvalidOperationException("The original concave edge must remain selectable.");
        return (body, input, guide);
    }

    private static Brep Strict(BrepRecord record)
    {
        BrepConverter.ValidateRecord(record);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        return BrepConverter.ToKernel(record, validateTopology: true);
    }

    private static bool IsMaterial(Brep body, Point3d point) =>
        body.ClassifyPoint(point, includeBoundary: false).Region is { } region && !body.GetRegion(region).IsVoid;

    private static TrimRecord ReadTrim(BrepRecord record, EdgeUseReferenceRecord use) =>
        record.Loops[record.Faces[use.Face].Loops[use.LoopIndex]].Trims[use.TrimIndex];
}
