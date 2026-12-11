// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays round_end_past_side_edge.rs::a_concave_round_whose_face_runs_on_past_the_end_face_builds.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class RevolvedWedgeRoundTests
{
    private const double Tolerance = 1e-8;
    private const double NativeAddedVolume = .0023953705877207227;

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_add_one_torus_while_preserving_both_original_cap_charts(bool reverse)
    {
        var (body, guide) = ReadStock(reverse);
        var input = BrepConverter.ToRecordWithRadialUses(body);
        var snapshot = JsonSerializer.Serialize(input);
        var accepted = ExactRoundBuilder.TryPrepareRevolvedWedgeRound(body, guide, .5, Tolerance, default, out var proof);
        await Assert.That(accepted).IsTrue();
        if (proof is null)
            throw new InvalidOperationException("The original cone and radial cap charts must contain the round contacts.");
        await Assert.That(proof.Patch.Centerline.Circle.Radius).IsEqualTo(49.699285517661274).Within(1e-11);
        await Assert.That(proof.Patch.Centerline.Circle.Center.X).IsEqualTo(.4063922988478175).Within(1e-11);
        await Assert.That(proof.Patch.Section.EndAngleRadians).IsEqualTo(17 * Math.PI / 180).Within(1e-12);
        await Assert.That(proof.Ring.LiftGap).IsLessThanOrEqualTo(Tolerance);
        await Assert.That(proof.Wedge.LiftGap).IsLessThanOrEqualTo(Tolerance);
        foreach (var end in new[] { proof.First, proof.Last })
        {
            var original = body.GetFace(end.Cap).Surface;
            await Assert.That(end.OldChartGap).IsLessThan(1e-11);
            await Assert.That(end.RibLiftGap).IsLessThanOrEqualTo(Tolerance);
            await Assert.That(end.CapSurface.ActiveSurfaceBounds).IsNotEqualTo(original.ActiveSurfaceBounds);
            await Assert.That(end.Ring.Spatial.DomainEnd).IsEqualTo(1.013209727063595).Within(1e-12);
            await Assert.That(end.Wedge.Spatial.DomainStart).IsEqualTo(.018681375168706).Within(1e-12);
            var a = end.Rib.ControlPoints[0];
            var b = end.Rib.ControlPoints[^1];
            await Assert.That(a.X).IsEqualTo(.05283890825454412).Within(1e-11);
            await Assert.That(double.Hypot(a.Y, a.Z)).IsEqualTo(50.05283890825454).Within(1e-11);
            await Assert.That(b.X).IsEqualTo(-.03508149758164568).Within(1e-11);
            await Assert.That(double.Hypot(b.Y, b.Z)).IsEqualTo(49.934021299054216).Within(1e-11);
        }

        await Assert.That(ExactRoundBuilder.TryInsertOpenRound(body, guide, .5, out var rounded, out var added, Tolerance)).IsTrue();
        if (rounded is null)
            throw new InvalidOperationException("The two original radial caps must close beside the exact torus.");
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(body))).IsEqualTo(snapshot);
        await Assert.That(added).IsEqualTo(new BrepFaceId(body.Faces.Length));
        await Assert.That((rounded.Faces.Length, rounded.Edges.Length, rounded.Vertices.Length, rounded.Loops.Length)).IsEqualTo((12, 26, 16, 14));
        await Assert.That(rounded.GetFace(proof.Ring.Face)).IsSameReferenceAs(body.GetFace(proof.Ring.Face));
        await Assert.That(rounded.GetFace(proof.Wedge.Face)).IsSameReferenceAs(body.GetFace(proof.Wedge.Face));
        foreach (var id in new[] { new BrepEdgeId(4), new BrepEdgeId(5), new BrepEdgeId(10), new BrepEdgeId(11) })
        {
            await Assert.That(rounded.GetEdge(id).Curve).IsSameReferenceAs(body.GetEdge(id).Curve);
            await Assert.That(rounded.GetEdge(id).Interval).IsEqualTo(body.GetEdge(id).Interval);
            var original = body.GetRadialEdgeUses(id).ToArray();
            var kept = rounded.GetRadialEdgeUses(id).ToArray();
            await Assert.That(kept.SequenceEqual(original)).IsTrue();
            foreach (var use in kept)
                await Assert.That(ReadTrim(rounded, use).ParameterCurve).IsSameReferenceAs(ReadTrim(body, use).ParameterCurve);
        }
        foreach (var end in new[] { proof.First, proof.Last })
        {
            var side = rounded.GetEdge(end.Wedge.Id);
            await Assert.That(side.Curve).IsSameReferenceAs(body.GetEdge(end.Wedge.Id).Curve);
            await Assert.That(side.Interval.HasSameBounds(end.Wedge.Spatial.DomainStart, end.Wedge.Spatial.DomainEnd)).IsTrue();
            var surface = rounded.GetFace(end.Cap).Surface;
            await Assert.That(surface.ActiveSurfaceBounds).IsEqualTo(end.CapSurface.ActiveSurfaceBounds);
            await Assert.That(surface.ControlPoints.SequenceEqual(end.CapSurface.ControlPoints)).IsTrue();
        }

        var record = BrepConverter.ToRecordWithRadialUses(rounded);
        BrepConverter.ValidateRecord(record);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var read = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(read.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(read.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(read.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(read.GetFace(added).SurfaceLabel is TorusFaceLabel { MinorRadius: .5 }).IsTrue();
        await Assert.That(read.GetVolume(1e-9) - body.GetVolume(1e-9)).IsEqualTo(NativeAddedVolume).Within(NativeAddedVolume / 1000);
        await Assert.That(BrepOperations.TryRoundSelectedEdgesWithRefusal(input, [new(guide, .5)], out var published,
            out var made, out var refusal)).IsTrue();
        await Assert.That(refusal).IsNull();
        await Assert.That(made.Length).IsEqualTo(1);
        await Assert.That(made[0]).IsEqualTo(added);
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(snapshot);
        if (published is null)
            throw new InvalidOperationException("The round must survive the ordinary portable entry point.");
        published.ValidateTopology(requireMatchingTrimParameters: true);
        var portable = BrepConverter.ToKernel(published, validateTopology: true);
        await Assert.That(portable.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(portable.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(portable.GetFace(added).SurfaceLabel is TorusFaceLabel { MinorRadius: .5 }).IsTrue();
        await Assert.That(portable.GetVolume(1e-9) - body.GetVolume(1e-9)).IsEqualTo(NativeAddedVolume).Within(NativeAddedVolume / 1000);
        var insideSector = At(49.995, 30);
        await Assert.That(IsMaterial(body, insideSector)).IsFalse();
        await Assert.That(IsMaterial(read, insideSector)).IsTrue();
        await Assert.That(IsMaterial(read, At(49.995, 20))).IsFalse();

        static Point3d At(double radius, double degrees)
        {
            var (sin, cos) = Math.SinCos(degrees * Math.PI / 180);
            return new(0, radius * cos, radius * sin);
        }
    }

    [Test]
    public async Task Should_leave_the_stock_unchanged_for_a_held_outside_orbit()
    {
        var (body, _) = ReadStock(reverse: false);
        var snapshot = JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(body));
        await Assert.That(ExactRoundBuilder.TryRoundRevolvedWedge(body, new(new(4), .5), Tolerance, default,
            out var rounded, out _)).IsFalse();
        await Assert.That(rounded).IsNull();
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(body))).IsEqualTo(snapshot);
    }

    private static (Brep Body, BrepEdgeId Guide) ReadStock(bool reverse)
    {
        var (ring, wedge) = RevolvedWedgeContactTests.CreateStock();
        var ordinary = reverse ? Brep.Boolean(wedge, ring, BrepBooleanOperation.Union, Tolerance) :
            Brep.Boolean(ring, wedge, BrepBooleanOperation.Union, Tolerance);
        var record = BrepConverter.ToRecordWithRadialUses(ordinary);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        var guide = Enumerable.Range(0, body.Edges.Length).Select(index => new BrepEdgeId(index))
            .Single(id => IsAtP(body.GetEdge(id)));
        return (body, guide);

        static bool IsAtP(BrepEdge edge) => new[] { edge.Interval.Min, edge.Interval.Midpoint, edge.Interval.Max }.All(time =>
        {
            var point = edge.Curve.Evaluate(time);
            return Math.Abs(point.X) < Tolerance && Math.Abs(double.Hypot(point.Y, point.Z) - 50) < Tolerance;
        });
    }

    private static BrepTrim ReadTrim(Brep body, BrepEdgeUseReference use) =>
        body.GetLoop(body.GetFace(use.Face).Loops[use.LoopIndex]).GetTrim(use.TrimIndex);

    private static bool IsMaterial(Brep body, Point3d point) =>
        body.ClassifyPoint(point, includeBoundary: false).Region is { } id ? !body.GetRegion(id).IsVoid :
            throw new InvalidOperationException("The section point must identify either solid or exterior material.");
}
