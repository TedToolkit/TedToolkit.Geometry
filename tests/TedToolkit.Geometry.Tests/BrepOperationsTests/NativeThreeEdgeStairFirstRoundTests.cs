// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the first operation in solidcore-ops/tests/blend.rs::stair_twin_rolled.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class NativeThreeEdgeStairFirstRoundTests
{
    private const double Tolerance = 1e-8;

    [Test]
    public async Task Should_round_the_convex_guide_and_continue_the_original_riser_front()
    {
        var source = ReadNativeStock();
        var before = Snapshot(source);
        var origin = new BrepVertexId(Array.FindIndex(source.Vertices.ToArray(), vertex => vertex.Point == default));
        await Assert.That((source.Faces.Length, source.Edges.Length, source.Vertices.Length, source.Loops.Length)).IsEqualTo((8, 18, 12, 8));
        await Assert.That(source.Edges.ToArray().Count(edge => edge.StartVertex == origin || edge.EndVertex == origin)).IsEqualTo(3);
        var guide = Pick(source, new(0, -5, 0));
        var heldConcave = Pick(source, new(5, 0, 0));
        var heldWall = Pick(source, new(0, 0, 5));
        var front = source.GetRadialEdgeUses(heldConcave).ToArray().Select(use => use.Face)
            .Intersect(source.GetRadialEdgeUses(heldWall).ToArray().Select(use => use.Face)).Single();
        var originalFront = source.GetFace(front);
        var accepted = ExactRoundBuilder.TryInsertOpenRound(source, guide, 1, out var rounded, out var added, Tolerance);
        await Assert.That(accepted).IsTrue();
        if (rounded is null)
            throw new InvalidOperationException("The first cylinder must close on the original near and far caps.");
        await Assert.That(Snapshot(source)).IsEqualTo(before);
        await Assert.That((rounded.Faces.Length, rounded.Edges.Length, rounded.Vertices.Length, rounded.Loops.Length)).IsEqualTo((9, 21, 14, 9));
        await Assert.That(added).IsEqualTo(new BrepFaceId(source.Faces.Length));
        await Assert.That(rounded.GetFace(front).Plane).IsSameReferenceAs(originalFront.Plane);
        var cover = rounded.GetFace(front).Surface.CoverCoincidentSurface(originalFront.Surface, Tolerance / 16,
            allowWrappedSeams: false);
        await Assert.That(cover.Status).IsEqualTo(CoincidentSurfaceCoverStatus.Covered);
        var originalChart = originalFront.Surface.ActiveSurfaceBounds;
        await Assert.That(cover.OtherMap).IsEqualTo((SurfaceCoverMap?)new SurfaceCoverMap(originalChart, originalChart));
        await Assert.That(rounded.GetFace(front).Surface.ActiveSurfaceBounds).IsNotEqualTo(originalChart);

        var clipped = rounded.GetEdge(heldConcave);
        await Assert.That(clipped.Curve).IsSameReferenceAs(source.GetEdge(heldConcave).Curve);
        await Assert.That(clipped.Interval.Min).IsEqualTo(0d);
        await Assert.That(clipped.Interval.Max).IsEqualTo(.9).Within(1e-12);
        var oldSeam = source.GetEdge(heldWall);
        var seam = rounded.GetEdge(heldWall);
        await Assert.That(seam.Interval.Min).IsEqualTo(-.1).Within(1e-12);
        await Assert.That(seam.Interval.Max).IsEqualTo(oldSeam.Interval.Max);
        var lowPoint = seam.Curve.Evaluate(seam.Interval.Min);
        await Assert.That(lowPoint.OffsetFrom(new(0, 0, -1)).Length).IsLessThan(1e-12);
        foreach (var time in new[] { 0d, .25, .5, .75, 1d })
        {
            await Assert.That(oldSeam.Curve.Evaluate(time).OffsetFrom(seam.Curve.Evaluate(time)).Length).IsLessThan(1e-12);
            foreach (var oldUse in source.GetRadialEdgeUses(heldWall).ToArray())
            {
                var use = rounded.GetRadialEdgeUses(heldWall).ToArray().Single(item => item.Face == oldUse.Face);
                await Assert.That(ReadTrim(source, oldUse).ParameterCurve.Evaluate(time)
                    .OffsetFrom(ReadTrim(rounded, use).ParameterCurve.Evaluate(time)).Length).IsLessThan(1e-12);
            }
        }

        var s = Math.Sqrt(.5);
        var arc = Pick(rounded, new(1 - s, 0, -1 + s));
        await Assert.That(rounded.GetEdge(arc).CurveLabel is Circle3d { Radius: var radius } &&
            Math.Abs(radius - 1) < 1e-12).IsTrue();
        await Assert.That(rounded.GetRadialEdgeUses(arc).ToArray().Select(use => use.Face).ToHashSet().SetEquals([front, added])).IsTrue();
        foreach (var edge in rounded.GetFaceEdgeIds(added).Concat([heldConcave, heldWall]))
            await Assert.That(rounded.TryBoundEdgeTrimGap(edge, Tolerance, out _)).IsTrue();
        var circle = (Circle3d)rounded.GetEdge(arc).CurveLabel!;
        await Assert.That(circle.Center.OffsetFrom(new(1, 0, -1)).Length).IsLessThan(1e-12);
        await Assert.That(rounded.TryGetFaceParametersAtPoint(front, new(.1, 0, -.1), Tolerance, out var capUv) &&
            rounded.ClassifyFaceUv(front, capUv, Tolerance).Location == BrepFacePointLocation.Interior).IsTrue();

        var record = BrepConverter.ToRecordWithRadialUses(rounded);
        BrepConverter.ValidateRecord(record);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var read = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(read.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(read.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(read.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(read.GetVolume(1e-9)).IsEqualTo(3000 - 10 * (1 - Math.PI / 4)).Within(1e-7);
        await Assert.That(read.GetFace(added).SurfaceLabel is CylinderFaceLabel { Radius: 1 }).IsTrue();
        await Assert.That(read.GetEdge(Pick(read, new(1 - s, 0, -1 + s))).CurveLabel is Circle3d).IsTrue();
        await Assert.That(IsMaterial(read, new(.1, -5, -.1))).IsFalse();
        await Assert.That(IsMaterial(read, new(.8, -5, -.25))).IsTrue();
        await Assert.That(IsMaterial(read, new(.1, .5, -.1))).IsTrue();

        var input = BrepConverter.ToRecordWithRadialUses(source);
        var portableAccepted = BrepOperations.TryRoundSelectedEdgesWithRefusal(input, [new(guide, 1)],
            out var portable, out var made, out var refusal);
        await Assert.That(portableAccepted).IsTrue();
        await Assert.That(refusal).IsNull();
        await Assert.That(made.SequenceEqual([added])).IsTrue();
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(before);
        if (portable is null)
            throw new InvalidOperationException("The selected convex stair round must publish a portable solid.");
        BrepConverter.ValidateRecord(portable);
        portable.ValidateTopology(requireMatchingTrimParameters: true);
        var restored = BrepConverter.ToKernel(portable, validateTopology: true);
        await Assert.That(restored.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(restored.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(restored.GetVolume(1e-9)).IsEqualTo(read.GetVolume(1e-9)).Within(1e-8);
        await Assert.That(restored.GetEdge(heldConcave).Interval).IsEqualTo(clipped.Interval);
        await Assert.That(restored.GetEdge(heldWall).Interval).IsEqualTo(seam.Interval);
        var portableArc = Pick(restored, new(1 - s, 0, -1 + s));
        await Assert.That(restored.GetEdge(portableArc).Interval).IsEqualTo(rounded.GetEdge(arc).Interval);
        await Assert.That(restored.GetEdge(portableArc).CurveLabel is Circle3d).IsTrue();
        var restoredPlane = restored.GetFace(front).Plane ?? throw new InvalidOperationException("The original riser must keep its plane.");
        var sourcePlane = originalFront.Plane ?? throw new InvalidOperationException("The original stock riser must be planar.");
        await Assert.That((restoredPlane.Origin, restoredPlane.AxisU, restoredPlane.AxisV))
            .IsEqualTo((sourcePlane.Origin, sourcePlane.AxisU, sourcePlane.AxisV));
    }

    [Test]
    public async Task Should_not_consume_the_original_concave_guide_as_the_first_convex_round()
    {
        var body = ReadNativeStock();
        var before = Snapshot(body);
        var wrong = Pick(body, new(5, 0, 0));
        await Assert.That(ExactRoundBuilder.TryRoundThreeEdgeStairFirst(body, new(wrong, 1), Tolerance, default, out var trial, out _))
            .IsFalse();
        await Assert.That(trial).IsNull();
        await Assert.That(Snapshot(body)).IsEqualTo(before);
    }

    internal static Brep ReadNativeStock()
    {
        var slab = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(0, -10, -10)), 10, 20, 10);
        var riser = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 10);
        var union = Brep.Boolean(slab, riser, BrepBooleanOperation.Union, Tolerance);
        var record = BrepConverter.ToRecordWithRadialUses(union);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        return BrepConverter.ToKernel(record, validateTopology: true);
    }

    private static string Snapshot(Brep body) => JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(body));

    private static BrepEdgeId Pick(Brep body, Point3d point) =>
        body.ClosestEdgeTo(point) is { Edge: { } id, Distance: < Tolerance } ? id :
            throw new InvalidOperationException("The pinned edge location is absent.");

    private static BrepTrim ReadTrim(Brep body, BrepEdgeUseReference use) =>
        body.GetLoop(body.GetFace(use.Face).Loops[use.LoopIndex]).GetTrim(use.TrimIndex);

    private static bool IsMaterial(Brep body, Point3d point) =>
        body.ClassifyPoint(point, includeBoundary: false).Region is { } id ? !body.GetRegion(id).IsVoid :
            throw new InvalidOperationException("The source witness must identify material or exterior.");
}
