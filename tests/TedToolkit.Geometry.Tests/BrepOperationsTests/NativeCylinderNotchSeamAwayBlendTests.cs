// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the seam-away rows of blend.rs::a_notch_s_round_and_chamfer_end_across_the_cylinder_s_seam.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class NativeCylinderNotchSeamAwayBlendTests
{
    [Test]
    [Arguments(1d, false)]
    [Arguments(-1d, false)]
    [Arguments(1d, true)]
    [Arguments(-1d, true)]
    public async Task Should_fill_the_seam_away_notch_with_two_ends_on_one_original_cylinder(double sign, bool chamfer)
    {
        var (input, source, guide) = Stock(120, sign);
        var snapshot = JsonSerializer.Serialize(input);
        await Assert.That(source.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(source.GetVolume(1e-9)).IsEqualTo(8300.44810207273).Within(2e-8);
        await Assert.That((source.Faces.Length, source.Edges.Length, source.Vertices.Length, source.Loops.Length)).IsEqualTo((5, 9, 6, 5));

        var accepted = chamfer
            ? ExactRoundBuilder.TryInsertOpenChamfer(source, guide, 1, out var kernel, out var face)
            : ExactRoundBuilder.TryInsertOpenRound(source, guide, 1, out kernel, out face);
        await Assert.That(accepted).IsTrue();
        var ordinary = TryPortable(input, guide, chamfer);
        await Assert.That(ordinary.Succeeded).IsTrue();
        await Assert.That(ordinary.Faces.Single()).IsEqualTo(face);
        await Assert.That(ordinary.Refusal).IsNull();
        await Assert.That(face.Index).IsEqualTo(5);
        if (kernel is null || ordinary.Record is null)
            throw new InvalidOperationException("The two ribs must close on the actual cylindrical owner.");
        var json = JsonSerializer.Serialize(ordinary.Record);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(kernel))).IsEqualTo(json);
        var record = JsonSerializer.Deserialize<BrepRecord>(json) ??
            throw new InvalidOperationException("The two-rib result must survive strict exchange.");
        var body = ReadStrict(record);
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length, body.Loops.Length)).IsEqualTo((6, 12, 8, 6));
        var expectedVolume = chamfer ? 8308.30452448294 : 8303.852506129;
        await Assert.That(body.GetVolume(1e-9)).IsEqualTo(expectedVolume).Within(8e-7);
        var addedPoint = new Point3d(0, sign * 5.1, 26.1);
        await Assert.That(IsMaterial(source, addedPoint)).IsFalse();
        await Assert.That(IsMaterial(body, addedPoint)).IsTrue();
        await Assert.That(IsMaterial(body, new(0, sign * 6.1, 27.1))).IsFalse();

        var cylinder = Enumerable.Range(0, source.Faces.Length).Select(i => new BrepFaceId(i))
            .Single(id => source.GetFace(id).SurfaceLabel is CylinderFaceLabel);
        var ribs = body.GetFaceEdgeIds(face).Intersect(body.GetFaceEdgeIds(cylinder)).ToArray();
        await Assert.That(ribs.Length).IsEqualTo(2);
        foreach (var id in ribs)
        {
            var edge = body.GetEdge(id);
            var a = edge.Curve.Evaluate(edge.Interval.Min);
            var b = edge.Curve.Evaluate(edge.Interval.Max);
            await Assert.That(a.Y).IsEqualTo(sign * 6).Within(1e-10);
            await Assert.That(a.Z).IsEqualTo(26d).Within(1e-10);
            await Assert.That(b.Y).IsEqualTo(sign * 5).Within(1e-10);
            await Assert.That(b.Z).IsEqualTo(27d).Within(1e-10);
            await Assert.That(Math.Abs(a.X)).IsEqualTo(Math.Sqrt(9.5 * 9.5 - 36)).Within(1e-10);
            await Assert.That(Math.Abs(b.X)).IsEqualTo(Math.Sqrt(9.5 * 9.5 - 25)).Within(1e-10);
            await Assert.That(Math.Sign(a.X)).IsEqualTo(Math.Sign(b.X));
            var owners = body.GetRadialEdgeUses(id).ToArray();
            await Assert.That(owners.Length).IsEqualTo(2);
            await Assert.That(owners.Select(use => use.Face).ToHashSet().SetEquals([cylinder, face])).IsTrue();
            foreach (var use in owners)
            {
                var owner = body.GetFace(use.Face);
                var trim = body.GetLoop(owner.Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
                var parameters = trim.ParameterCurve ?? throw new InvalidOperationException("Every fitted rib needs both owner trims.");
                await Assert.That((parameters.DomainStart, parameters.DomainEnd)).IsEqualTo((edge.Interval.Min, edge.Interval.Max));
                await Assert.That(CurveGapQueries.TryBoundLiftGapInDomain(edge.Curve, parameters, owner.Surface,
                    owner.ModeledDomain ?? owner.Surface.ActiveSurfaceBounds, edge.Interval, 5e-9, default, out _,
                    allowPolynomialTaylor: true, usePolynomialPieces: true)).IsTrue();
            }
        }
        await Assert.That(Math.Sign(body.GetEdge(ribs[0]).Curve.Evaluate(body.GetEdge(ribs[0]).Interval.Min).X) ==
            -Math.Sign(body.GetEdge(ribs[1]).Curve.Evaluate(body.GetEdge(ribs[1]).Interval.Min).X)).IsTrue();

        // The cap faces and the original same-face seam remain on their authored charts.
        foreach (var cap in new[] { 0, 1 })
        {
            await Assert.That(JsonSerializer.Serialize(record.Faces[cap])).IsEqualTo(JsonSerializer.Serialize(input.Faces[cap]));
            foreach (var loop in input.Faces[cap].Loops)
                await Assert.That(JsonSerializer.Serialize(record.Loops[loop])).IsEqualTo(JsonSerializer.Serialize(input.Loops[loop]));
        }
        await Assert.That(JsonSerializer.Serialize(record.Faces[cylinder.Index])).IsEqualTo(JsonSerializer.Serialize(input.Faces[cylinder.Index]));
        var seam = body.GetFaceEdgeIds(cylinder).Single(id =>
            body.GetRadialEdgeUses(id).ToArray() is [var first, var second] && first.Face == cylinder && second.Face == cylinder);
        await Assert.That(JsonSerializer.Serialize(record.Edges[seam.Index])).IsEqualTo(JsonSerializer.Serialize(input.Edges[seam.Index]));
        var oldSeamUses = input.Edges[seam.Index].Uses ?? throw new InvalidOperationException("Original seam needs its two authored uses.");
        foreach (var use in oldSeamUses)
            await Assert.That(JsonSerializer.Serialize(Trim(record, use))).IsEqualTo(JsonSerializer.Serialize(Trim(input, use)));

        var clipped = new List<int>();
        for (var i = 0; i < input.Edges.Length; i++)
        {
            if (i == guide.Index)
                continue;
            var before = input.Edges[i];
            var after = record.Edges[i];
            await Assert.That(JsonSerializer.Serialize(after.Curve)).IsEqualTo(JsonSerializer.Serialize(before.Curve));
            if (before.Start == after.Start && before.End == after.End)
                continue;
            clipped.Add(i);
            await Assert.That(new ParameterInterval(after.Start, after.End).IsContainedBy(new(before.Start, before.End))).IsTrue();
            var oldOwners = before.Uses ?? throw new InvalidOperationException("A retained end edge needs both original owners.");
            var newOwners = after.Uses ?? throw new InvalidOperationException("A shortened end edge needs both clipped clocks.");
            await Assert.That(newOwners.Select(use => (use.Face, use.LoopIndex, use.IsUpper))
                .SequenceEqual(oldOwners.Select(use => (use.Face, use.LoopIndex, use.IsUpper)))).IsTrue();
            for (var j = 0; j < oldOwners.Length; j++)
            {
                var prior = Trim(input, oldOwners[j]);
                var clippedTrim = Trim(record, newOwners[j]);
                await Assert.That(JsonSerializer.Serialize(clippedTrim.ParameterCurve)).IsEqualTo(JsonSerializer.Serialize(prior.ParameterCurve));
                await Assert.That(clippedTrim.ParameterInterval).IsEqualTo((TrimIntervalRecord?)new TrimIntervalRecord(after.Start, after.End));
            }
        }
        await Assert.That(clipped.SequenceEqual([3, 5, 6, 7])).IsTrue();
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(source))).IsEqualTo(snapshot);
    }

    [Test]
    public async Task Should_hold_the_literal_source_when_its_required_rib_crosses_the_authored_seam()
    {
        var (input, source, guide) = Stock(35.13, 1);
        var snapshot = JsonSerializer.Serialize(input);
        await Assert.That(source.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        foreach (var chamfer in new[] { false, true })
        {
            await Assert.That(ExactRoundBuilder.TryInsertSeamAwayCylinderNotchBlend(source, guide, 1, chamfer, 1e-8,
                default, out var result, out _)).IsFalse();
            await Assert.That(result).IsNull();
        }
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(source))).IsEqualTo(snapshot);
    }

    [Test]
    [Arguments(1d, false)]
    [Arguments(-1d, false)]
    [Arguments(1d, true)]
    [Arguments(-1d, true)]
    public async Task Should_refuse_a_setback_beyond_the_original_notch_rim_and_generator(double sign, bool chamfer)
    {
        var (input, source, guide) = Stock(120, sign);
        var snapshot = JsonSerializer.Serialize(input);
        await Assert.That(source.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        const double setback = 10;
        await Assert.That(ExactRoundBuilder.TryInsertSeamAwayCylinderNotchBlend(source, guide, setback, chamfer,
            1e-8, default, out var scoped, out var made)).IsFalse();
        await Assert.That(scoped).IsNull();
        await Assert.That(made).IsEqualTo(default(BrepFaceId));

        var accepted = chamfer
            ? ExactRoundBuilder.TryInsertOpenChamfer(source, guide, setback, out var kernel, out _)
            : ExactRoundBuilder.TryInsertOpenRound(source, guide, setback, out kernel, out _);
        await Assert.That(accepted).IsFalse();
        await Assert.That(kernel).IsNull();
        var ordinary = TryPortable(input, guide, chamfer, setback);
        await Assert.That(ordinary.Succeeded).IsFalse();
        await Assert.That(ordinary.Record).IsNull();
        await Assert.That(ordinary.Faces.Length).IsEqualTo(0);
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(snapshot);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(source))).IsEqualTo(snapshot);
    }

    private static (bool Succeeded, BrepRecord? Record, BrepFaceId[] Faces, object? Refusal) TryPortable(BrepRecord input,
        BrepEdgeId guide, bool chamfer, double size = 1)
    {
        if (chamfer)
        {
            var completed = BrepOperations.TryBlendRunOutWithDiagnostics(input, [guide], BrepBlendRunOutKind.Chamfer,
                [size], out var result, out var faces, out var refusal);
            return (completed, result, faces.ToArray(), refusal);
        }
        var rounded = BrepOperations.TryRoundSelectedEdgesWithRefusal(input, [new(guide, size)],
            out var record, out var created, out var reason);
        return (rounded, record, created.ToArray(), reason);
    }

    private static (BrepRecord Record, Brep Body, BrepEdgeId Guide) Stock(double degrees, double sign)
    {
        var seam = double.DegreesToRadians(degrees) * sign;
        var path = new CircularArc3d(new Circle3d(Frame3d.Identity, 9.5), seam, seam + Math.Tau);
        var cylinder = BrepPrimitives.CreateExtrusion([path], new(0, 0, 1), 30);
        var frame = Frame3d.Identity.Translate(new(-10, sign > 0 ? 5 : -13, 26));
        var tool = BrepPrimitives.CreateBox(frame, 20, 8, 6);
        var record = BrepOperations.Boolean(BrepConverter.ToRecordWithRadialUses(cylinder), BrepConverter.ToRecordWithRadialUses(tool),
            BrepBooleanOperation.Difference) ?? throw new InvalidOperationException("The original notch must subtract normally.");
        var stock = ReadStrict(record);
        var guide = stock.ClosestEdgeTo(new(0, sign * 5, 26))?.Edge ??
            throw new InvalidOperationException("The original concave notch guide must be selectable.");
        return (record, stock, guide);
    }

    private static Brep ReadStrict(BrepRecord record)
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
