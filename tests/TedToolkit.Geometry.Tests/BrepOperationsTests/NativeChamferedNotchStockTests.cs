// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the two Boolean operands and the first chamfer in
// solidcore-ops/tests/blend.rs::rounds_meet_a_chord_round_at_a_chamfered_notch.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class NativeChamferedNotchStockTests
{
    private const double Proof = 1e-8;

    [Test]
    public async Task Should_chamfer_exactly_to_both_original_notch_tips()
    {
        var (record, stock, guide) = ReadStock();
        var original = JsonSerializer.Serialize(record);
        await Assert.That(stock.GetVolume(1e-9)).IsEqualTo(7000).Within(Proof);
        await Assert.That(stock.GetEdge(guide).Interval).IsEqualTo(new ParameterInterval(0, .5));
        await Assert.That(ExactRoundBuilder.TryInsertOpenChamfer(stock, guide, 10, out var direct, out var directFace)).IsTrue();

        await Assert.That(BrepOperations.TryChamferOpenEdge(record, guide, 10, out var result, out var facet, out var refusal))
            .IsTrue();
        await Assert.That(refusal).IsNull();
        await Assert.That(facet).IsEqualTo(directFace);
        await Assert.That(JsonSerializer.Serialize(result)).IsEqualTo(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(direct!)));
        await Assert.That(JsonSerializer.Serialize(record)).IsEqualTo(original);

        var portable = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(result))
            ?? throw new InvalidOperationException("The result must survive a strict record round trip.");
        portable.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(portable, validateTopology: true);
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length, body.Loops.Length)).IsEqualTo((10, 22, 14, 10));
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));
        var check = body.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(check.IsValid).IsTrue().Because(string.Join(" | ", check.Findings));
        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();
        // The guide spans ten units and its equal setbacks take a right triangle of area fifty.
        await Assert.That(body.GetVolume(1e-9)).IsEqualTo(6500).Within(Proof);
        await Assert.That(IsMaterial(body, new(-5, 5, 4))).IsFalse();
        await Assert.That(IsMaterial(body, new(-5, 5, 6))).IsTrue();
        await Assert.That(IsMaterial(body, new(5, 5, 9))).IsFalse();
        await Assert.That(IsMaterial(body, new(5, 5, 11))).IsTrue();

        var face = body.GetFace(facet);
        await Assert.That(face.Plane).IsNotNull();
        await Assert.That(face.Surface.ControlPoints.ToArray().All(p => Math.Abs(p.Z - p.Y) <= Proof)).IsTrue();
        var perimeter = body.GetLoop(face.Loops[0]).Edges.ToArray();
        await Assert.That(perimeter.Length).IsEqualTo(4);
        var tips = perimeter.Select(use => body.GetEdge(use.Edge).StartVertex!.Value)
            .Select(vertex => body.GetVertex(vertex).Point).ToHashSet();
        await Assert.That(tips.SetEquals([new(-10, 0, 0), new(0, 0, 0), new(0, 10, 10), new(-10, 10, 10)])).IsTrue();
        var owners = perimeter.Select(use => body.GetRadialEdgeUses(use.Edge).ToArray().Single(item => item.Face != facet).Face);
        await Assert.That(owners.ToHashSet().SetEquals([new(0), new(2), new(5), new(7)])).IsTrue();
        foreach (var use in perimeter)
            await Assert.That(body.TryBoundEdgeTrimGap(use.Edge, Proof, out var gap) && gap < Proof).IsTrue();

        for (var i = 0; i < stock.Faces.Length; i++)
        {
            var id = new BrepFaceId(i);
            var prior = stock.GetFace(id);
            var kept = body.GetFace(id);
            await Assert.That(PlaneBasis(kept)).IsEqualTo(PlaneBasis(prior));
            await Assert.That(kept.ModeledDomain).IsEqualTo(prior.ModeledDomain);
        }

        await CheckEdgeClock(FindEdge(stock, new(-10, -5, 0)), new(0, .5));
        await CheckEdgeClock(FindEdge(stock, new(-10, 10, 15)), new(0, .5));
        await CheckEdgeClock(FindEdge(stock, new(5, 0, 0)), new(0, 1));
        await CheckEdgeClock(FindEdge(stock, new(5, 10, 10)), new(0, 1));
        await CheckEdgeClock(FindEdge(stock, new(0, 0, 5)), new(0, 1));

        async Task CheckEdgeClock(BrepEdgeId id, ParameterInterval interval)
        {
            var prior = stock.GetEdge(id);
            var kept = body.GetEdge(id);
            await Assert.That(kept.Curve).IsEqualTo(prior.Curve);
            await Assert.That(kept.Interval).IsEqualTo(interval);
            await Assert.That(kept.Tolerance).IsEqualTo(prior.Tolerance);
            await Assert.That(body.TryBoundEdgeTrimGap(id, Proof, out var gap) && gap < Proof).IsTrue();

            var authored = stock.GetRadialEdgeUses(id).ToArray();
            await Assert.That(authored.Length).IsEqualTo(2);
            var current = body.GetRadialEdgeUses(id).ToArray();
            await Assert.That(current.Length).IsEqualTo(2);
            foreach (var before in authored)
            {
                var after = current.Single(use => (use.Face, use.LoopIndex, use.IsUpper) == (before.Face, before.LoopIndex, before.IsUpper));
                var oldTrim = stock.GetLoop(stock.GetFace(before.Face).Loops[before.LoopIndex]).GetTrim(before.TrimIndex);
                var newTrim = body.GetLoop(body.GetFace(after.Face).Loops[after.LoopIndex]).GetTrim(after.TrimIndex);
                await Assert.That(newTrim.Edge).IsEqualTo((BrepEdgeId?)id);
                await Assert.That((newTrim.ParameterCurve.DomainStart, newTrim.ParameterCurve.DomainEnd)).IsEqualTo((interval.Min, interval.Max));
                foreach (var parameter in new[] { interval.Min, interval.Midpoint, interval.Max })
                    await Assert.That(newTrim.ParameterCurve.Evaluate(parameter)).IsEqualTo(oldTrim.ParameterCurve.Evaluate(parameter));
            }
        }
    }

    [Test]
    [Arguments(9d, 6595d)]
    [Arguments(2d, 6980d)]
    public async Task Should_keep_the_ordinary_chamfer_when_both_notch_legs_have_room(double setback, double expectedVolume)
    {
        var (record, _, guide) = ReadStock();
        await Assert.That(BrepOperations.TryChamferOpenEdge(record, guide, setback, out var result, out _, out var refusal)).IsTrue();
        await Assert.That(refusal).IsNull();
        var body = BrepConverter.ToKernel(result!, validateTopology: true);
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length, body.Loops.Length)).IsEqualTo((10, 24, 16, 10));
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.GetVolume(1e-9)).IsEqualTo(expectedVolume).Within(Proof);
    }

    [Test]
    public async Task Should_refuse_a_setback_that_passes_the_two_notch_tips()
    {
        var (record, stock, guide) = ReadStock();
        var original = JsonSerializer.Serialize(record);
        await Assert.That(ExactRoundBuilder.TryInsertOpenChamfer(stock, guide, 11, out var direct, out _)).IsFalse();
        await Assert.That(direct).IsNull();
        await Assert.That(BrepOperations.TryChamferOpenEdge(record, guide, 11, out var result, out _, out var refusal)).IsFalse();
        await Assert.That(result).IsNull();
        await Assert.That(refusal).IsNull();
        await Assert.That(JsonSerializer.Serialize(record)).IsEqualTo(original);
    }

    private static (Point3d, Vector3d, Vector3d) PlaneBasis(BrepFace face)
    {
        var plane = face.Plane ?? throw new InvalidOperationException("A retained support must remain planar.");
        return (plane.Origin, plane.AxisU, plane.AxisV);
    }

    private static (BrepRecord Record, Brep Body, BrepEdgeId Guide) ReadStock()
    {
        var frame = Frame3d.Identity;
        var outer = BrepPrimitives.CreateBox(frame.Translate(new(-10, -10, 0)), 20, 20, 20);
        var notch = BrepPrimitives.CreateBox(frame, 10, 10, 10);
        var record = BrepOperations.Boolean(BrepConverter.ToRecordWithRadialUses(outer),
            BrepConverter.ToRecordWithRadialUses(notch), BrepBooleanOperation.Difference);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        return (record, body, FindEdge(body, new(-5, 10, 0)));
    }

    private static BrepEdgeId FindEdge(Brep body, Point3d point) =>
        body.ClosestEdgeTo(point) is { Edge: { } edge, Distance: < Proof } ? edge :
            throw new InvalidOperationException("The native guide station must lie on its original edge.");

    private static bool IsMaterial(Brep body, Point3d point) =>
        body.ClassifyPoint(point, includeBoundary: false).Region is { } id &&
        body.GetRegion(id) is { IsExterior: false, IsVoid: false };
}
