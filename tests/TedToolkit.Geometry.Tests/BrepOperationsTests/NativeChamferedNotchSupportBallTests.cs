// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays solidcore-ops/tests/blend.rs::rounds_meet_a_chord_round_at_a_chamfered_notch.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class NativeChamferedNotchSupportBallTests
{
    private const double Proof = 1e-8;
    private const double FilletRadius = 2;
    private static readonly double ChordRadius = 6 / Math.Sqrt(2);

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_join_all_four_notch_rounds_through_the_support_change_ball_and_torus(bool reversePicks)
    {
        var (stock, original, guides) = ReadStock();
        var source = JsonSerializer.Serialize(stock);
        var selection = Array.ConvertAll(guides, id => new BrepEdgeRound(id, FilletRadius));
        if (reversePicks)
            Array.Reverse(selection);
        if (!BrepOperations.TryRoundSelectedEdgesWithRefusal(stock, selection, out var result, out var made, out var refusal))
            throw new InvalidOperationException($"The four native notch rounds were refused: {refusal}");
        await Assert.That(refusal).IsNull();
        await Assert.That(JsonSerializer.Serialize(stock)).IsEqualTo(source);
        var record = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(result))
            ?? throw new InvalidOperationException("The blended solid must survive JSON exchange.");
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        var check = body.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(check.IsValid).IsTrue().Because(string.Join(" | ", check.Findings));
        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length, body.Loops.Length)).IsEqualTo((17, 39, 24, 17));
        await Assert.That(made.Select(id => id.Index).ToArray()).IsEquivalentTo(Enumerable.Range(original.Faces.Length, 6).ToArray());
        var volumeLoss = original.GetVolume(1e-8) - body.GetVolume(1e-8);
        await Assert.That(volumeLoss).IsGreaterThan(1e-3);
        await Assert.That(volumeLoss).IsLessThan(4 * (1 - Math.PI / 4) * 4 * 12);

        var q = (Math.Sqrt(2) - 1) * FilletRadius;
        var major = ChordRadius + FilletRadius;
        var run = Math.Sqrt((major - ChordRadius - q) * (major + ChordRadius + q));
        var expectedCenter = new Point3d(ChordRadius - run, -q, FilletRadius);
        var ball = made.Single(id => body.GetFace(id).SurfaceLabel is BallPatchLabel);
        var torus = made.Single(id => body.GetFace(id).SurfaceLabel is TorusFaceLabel);
        var elliptic = made.Single(id => body.GetFace(id).SurfaceLabel is null);
        var diagonal = made.Single(id => body.GetFace(id).SurfaceLabel is CylinderFaceLabel cylinder &&
            Math.Abs(cylinder.Frame.ZAxis.X) < Proof);
        var ballFace = body.GetFace(ball);
        var ballLabel = (BallPatchLabel)ballFace.SurfaceLabel!;
        var torusLabel = (TorusFaceLabel)body.GetFace(torus).SurfaceLabel!;
        await Assert.That(ballLabel.Radius).IsEqualTo(FilletRadius);
        await Assert.That(ballLabel.Center.OffsetFrom(expectedCenter).Length).IsLessThan(1e-12);
        await Assert.That(ballFace.TryGetBallPatch(out _)).IsTrue();
        await Assert.That(torusLabel.MajorRadius).IsEqualTo(major).Within(1e-12);
        await Assert.That(torusLabel.MinorRadius).IsEqualTo(FilletRadius);
        await Assert.That(body.GetFace(torus).Surface.LiesOnAnalyticSupport(
            new TorusSurface3d(torusLabel.Frame, torusLabel.MajorRadius, torusLabel.MinorRadius))).IsTrue();

        var quarter = Shared(ball, torus);
        var transfer = Shared(elliptic, diagonal);
        var common = body.GetEdge(transfer);
        var first = common.Curve.Evaluate(common.Interval.Min);
        var last = common.Curve.Evaluate(common.Interval.Max, SplineKnotSide.Left);
        var wallFoot = new Point3d(0, ChordRadius, ChordRadius + Math.Sqrt(2) * FilletRadius);
        var bevelFoot = new Point3d(-FilletRadius, ChordRadius + FilletRadius / Math.Sqrt(2), ChordRadius + FilletRadius / Math.Sqrt(2));
        await Assert.That(first.OffsetFrom(bevelFoot).Length).IsLessThan(1e-12);
        await Assert.That(last.OffsetFrom(wallFoot).Length).IsLessThan(1e-12);
        await Assert.That(body.GetEdge(quarter).Curve.Evaluate(body.GetEdge(quarter).Interval.Min)
            .OffsetFrom(new(expectedCenter.X, expectedCenter.Y, 0)).Length).IsLessThan(1e-12);

        var editedEdges = made.SelectMany(id => body.GetFaceEdgeIds(id)).Distinct().ToArray();
        await Assert.That(editedEdges.Length).IsEqualTo(18);
        foreach (var id in editedEdges)
        {
            var edge = body.GetEdge(id);
            var uses = body.GetRadialEdgeUses(id).ToArray();
            await Assert.That(uses.Length).IsEqualTo(2);
            foreach (var use in uses)
            {
                var trim = body.GetLoop(body.GetFace(use.Face).Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
                await Assert.That((trim.ParameterCurve.DomainStart, trim.ParameterCurve.DomainEnd))
                    .IsEqualTo((edge.Interval.Min, edge.Interval.Max));
            }
            await Assert.That(body.TryBoundEdgeTrimGap(id, Proof, out var gap) && gap <= Proof).IsTrue();
        }

        var roofRidge = FindEdge(original, new(5, 10, 10));
        await Assert.That(body.GetEdge(roofRidge).Interval.Min).IsEqualTo(-FilletRadius / 10).Within(1e-12);
        await Assert.That(body.GetEdge(roofRidge).Interval.Max).IsEqualTo(1);
        await CheckHeld(roofRidge);
        var roofWall = FindEdge(original, new(0, 8, 10));
        var outerBevel = FindEdge(original, new(-5, 10, 10));
        var leftSeam = FindEdge(original, new(0, ChordRadius, 8));
        var rightSeam = FindEdge(original, new(ChordRadius, 0, 8));
        await Assert.That(body.GetEdge(roofWall).Interval.Min).IsEqualTo(Math.Sqrt(2) * FilletRadius / 10).Within(1e-12);
        await Assert.That(body.GetEdge(outerBevel).Interval.Min).IsEqualTo(FilletRadius / 10).Within(1e-12);
        await Assert.That(body.GetEdge(leftSeam).Interval.Min).IsEqualTo(Math.Sqrt(2) * FilletRadius / (10 - ChordRadius)).Within(1e-12);
        await Assert.That(body.GetEdge(rightSeam).Interval.Min).IsEqualTo(FilletRadius / 10).Within(1e-12);
        foreach (var id in new[] { roofWall, outerBevel, leftSeam, rightSeam })
        {
            await Assert.That(JsonSerializer.Serialize(record.Edges[id.Index].Curve))
                .IsEqualTo(JsonSerializer.Serialize(stock.Edges[id.Index].Curve));
            await CheckHeld(id);
        }

        BrepEdgeId Shared(BrepFaceId a, BrepFaceId b) =>
            body.GetFaceEdgeIds(a).Intersect(body.GetFaceEdgeIds(b)).Single();

        async Task CheckHeld(BrepEdgeId id)
        {
            var before = original.GetEdge(id);
            var after = body.GetEdge(id);
            var from = Math.Max(before.Interval.Min, after.Interval.Min);
            var to = Math.Min(before.Interval.Max, after.Interval.Max);
            var uses = body.GetRadialEdgeUses(id).ToArray();
            foreach (var use in original.GetRadialEdgeUses(id).ToArray())
            {
                var held = uses.Single(item => (item.Face, item.LoopIndex, item.IsUpper) == (use.Face, use.LoopIndex, use.IsUpper));
                var oldUv = original.GetLoop(original.GetFace(use.Face).Loops[use.LoopIndex]).GetTrim(use.TrimIndex).ParameterCurve;
                var newUv = body.GetLoop(body.GetFace(held.Face).Loops[held.LoopIndex]).GetTrim(held.TrimIndex).ParameterCurve;
                foreach (var clock in new[] { from, (from + to) / 2, to })
                {
                    await Assert.That(before.Curve.Evaluate(clock).OffsetFrom(after.Curve.Evaluate(clock)).Length).IsLessThan(1e-12);
                    await Assert.That(oldUv.Evaluate(clock).OffsetFrom(newUv.Evaluate(clock)).Length).IsLessThan(1e-12);
                }
            }
        }
    }

    [Test]
    public async Task Should_refuse_when_the_round_ball_cannot_fit_inside_the_proved_chord_support()
    {
        var (stock, _, guides) = ReadStock();
        var source = JsonSerializer.Serialize(stock);
        await Assert.That(BrepOperations.TryRoundSelectedEdgesWithRefusal(stock, Array.ConvertAll(guides, id => new BrepEdgeRound(id, 6)),
            out var result, out var made, out _)).IsFalse();
        await Assert.That(result).IsNull();
        await Assert.That(made.IsEmpty).IsTrue();
        await Assert.That(JsonSerializer.Serialize(stock)).IsEqualTo(source);
    }

    private static (BrepRecord Record, Brep Body, BrepEdgeId[] Guides) ReadStock()
    {
        var frame = Frame3d.Identity;
        var outer = BrepPrimitives.CreateBox(frame.Translate(new(-10, -10, 0)), 20, 20, 20);
        var notch = BrepPrimitives.CreateBox(frame, 10, 10, 10);
        var original = BrepOperations.Boolean(BrepConverter.ToRecordWithRadialUses(outer),
            BrepConverter.ToRecordWithRadialUses(notch), BrepBooleanOperation.Difference);
        var rim = FindEdge(BrepConverter.ToKernel(original, validateTopology: true), new(-5, 10, 0));
        if (!BrepOperations.TryChamferOpenEdge(original, rim, 10, out var chamfered, out _, out _))
            throw new InvalidOperationException("The four rounds require the native exact C10 stock.");
        var upright = FindEdge(BrepConverter.ToKernel(chamfered, validateTopology: true), new(0, 0, 5));
        if (!BrepOperations.TryRoundSelectedEdgesWithRefusal(chamfered, [new(upright, ChordRadius)], out var stock, out _, out _))
            throw new InvalidOperationException("The four rounds require the native orthogonal chord stock.");
        var body = BrepConverter.ToKernel(stock, validateTopology: true);
        var half = (10 + ChordRadius) / 2;
        var diagonal = ChordRadius - 3;
        return (stock, body, [FindEdge(body, new(0, half, half)), FindEdge(body, new(diagonal, diagonal, diagonal)),
            FindEdge(body, new(half, 0, 0)), FindEdge(body, new((-10 + ChordRadius) / 2, 0, 0))]);
    }

    private static BrepEdgeId FindEdge(Brep body, Point3d point) =>
        body.ClosestEdgeTo(point) is { Edge: { } edge, Distance: < Proof } ? edge :
            throw new InvalidOperationException("The native physical station must lie on its original edge.");
}
