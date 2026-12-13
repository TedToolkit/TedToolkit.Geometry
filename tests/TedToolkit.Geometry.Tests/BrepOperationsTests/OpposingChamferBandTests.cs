// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays solidcore-ops/tests/blend_crossing.rs::chamfers_consuming_a_skewed_land_are_refused_with_fit (#21417).

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class OpposingChamferBandTests
{
    [Test]
    [Arguments(1d, .4984662432367505, 2d)]
    [Arguments(.001, .4999999984567939, 2d)]
    [Arguments(-.000001, .4999995, 11d)]
    public async Task Should_measure_the_first_contact_between_skewed_pocket_bands(double skew, double expected, double y)
    {
        var (body, record, slot, trench) = MakeLand(skew);
        var snapshot = JsonSerializer.Serialize(record);
        var shared = body.GetRadialEdgeUses(slot).ToArray().Select(s => s.Face)
            .Intersect(body.GetRadialEdgeUses(trench).ToArray().Select(s => s.Face)).Single();
        foreach (var (first, second, width) in new[] { (slot, trench, .9), (trench, slot, 1d) })
        {
            var ok = BrepOperations.TryBlendRunOutWithDiagnostics(record, [first, second], BrepBlendRunOutKind.Chamfer,
                [width, width], out var result, out var faces, out var reason);
            await Assert.That(ok).IsFalse();
            await Assert.That(result).IsNull();
            await Assert.That(faces.IsEmpty).IsTrue();
            var overlap = (BrepBlendRunOutRefusal.BandsOverlap)reason!;
            await Assert.That((overlap.FirstEdge, overlap.SecondEdge, overlap.SharedFace)).IsEqualTo((first, second, shared));
            await Assert.That(overlap.ContactSetback).IsEqualTo(expected).Within(1e-9);
            await Assert.That(overlap.At.X).IsEqualTo(54 + expected).Within(1e-9);
            await Assert.That(overlap.At.Y).IsEqualTo(y).Within(1e-8);
            await Assert.That(overlap.At.Z).IsEqualTo(18).Within(1e-10);
        }
        await Assert.That(JsonSerializer.Serialize(record)).IsEqualTo(snapshot);
    }

    [Test]
    [Arguments(1d, .498, false)]
    [Arguments(.001, .49, true)]
    [Arguments(-.000001, .49, false)]
    public async Task Should_build_both_pocket_chamfers_below_the_native_contact_limit(double skew, double width, bool reverse)
    {
        var (source, record, slot, trench) = MakeLand(skew);
        var before = JsonSerializer.Serialize(record);
        BrepEdgeId[] picks = reverse ? [trench, slot] : [slot, trench];
        var ok = BrepOperations.TryBlendRunOutWithDiagnostics(record, picks, BrepBlendRunOutKind.Chamfer,
            [width, width], out var result, out var created, out var refusal);
        await Assert.That(ok).IsTrue();
        await Assert.That(refusal).IsNull();
        await Assert.That(created.Length).IsEqualTo(2);
        var cut = BrepConverter.ToKernel(result!, validateTopology: true);
        await Assert.That(cut.CheckBrep(BrepValidationLevel.Full).IsValid && cut.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(cut.Faces.Length).IsEqualTo(source.Faces.Length + 2);
        var expectedRemoved = width * width * .5 * (Math.Sqrt(81 + skew * skew) + 11.5);
        await Assert.That(source.GetVolume(1e-10) - cut.GetVolume(1e-10)).IsEqualTo(expectedRemoved).Within(1e-7);
        foreach (var (face, length) in created.Zip(reverse ? new[] { 11.5, Math.Sqrt(81 + skew * skew) } :
                                                         new[] { Math.Sqrt(81 + skew * skew), 11.5 }))
        {
            var bevel = cut.GetFace(face);
            await Assert.That(bevel.Loops.Length).IsEqualTo(1);
            await Assert.That(cut.GetLoop(bevel.Loops[0]).Edges.Length).IsEqualTo(4);
            var area = cut.GetFaceArea(face, 1e-9);
            await Assert.That(area).IsEqualTo(Math.Sqrt(2) * width * length).Within(1e-7);
        }
        await Assert.That(JsonSerializer.Serialize(record)).IsEqualTo(before);
    }

    [Test]
    public async Task Should_leave_a_below_contact_request_out_of_the_overlap_diagnosis()
    {
        var (_, record, slot, trench) = MakeLand(1);
        foreach (var widths in new[] { new[] { .498, .498 }, new[] { 1d, .25 } })
        {
            _ = BrepOperations.TryBlendRunOutWithDiagnostics(record, [slot, trench], BrepBlendRunOutKind.Chamfer,
                widths, out _, out _, out var reason);
            await Assert.That(reason is BrepBlendRunOutRefusal.BandsOverlap).IsFalse();
        }
    }

    private static (Brep Body, BrepRecord Record, BrepEdgeId Slot, BrepEdgeId Trench) MakeLand(double skew)
    {
        var outer = BrepPrimitives.CreateBox(default, 230, 96, 18);
        Point2d[] corners = [new(55, 2), new(55 + skew, 11), new(225, 11), new(225, 2)];
        var loop = new PlanarProfileLoop([.. corners.Select((p, i) => new ProfileLine(p, corners[(i + 1) % corners.Length]))]);
        var slot = BrepPrimitives.CreateProfilePrism(new(loop), Frame3d.Identity, 5, 18);
        var trench = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(34, .75, 11.25)), 20, 11.5, 7.75);
        var part = Brep.Boolean(Brep.Boolean(outer, slot, BrepBooleanOperation.Difference), trench, BrepBooleanOperation.Difference);
        // The Boolean's affine face lifts can differ by a few ulps. Cover the measured differences before Record exchange.
        part = part.UpdateTolerances().Body;
        var record = BrepConverter.ToRecordWithRadialUses(part);
        var restored = BrepConverter.ToKernel(record, validateTopology: true);
        if (!restored.CheckBrep(BrepValidationLevel.Full).IsValid)
            throw new InvalidOperationException("The assembled land must pass Full validation before the fit diagnostic.");
        return (restored, record, Pick(new(55 + .5 * skew, 6.5, 18)), Pick(new(54, 6.5, 18)));

        BrepEdgeId Pick(Point3d target) => Enumerable.Range(0, restored.Edges.Length).Select(i => new BrepEdgeId(i)).Single(id =>
        {
            var edge = restored.GetEdge(id);
            return edge.Curve.Evaluate(edge.Interval.Midpoint).OffsetFrom(target).Length < 1e-7;
        });
    }
}
