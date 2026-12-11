// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the preparation of the native short-arc round corner in blend.rs (#17511).

using System.Text.Json;
using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class NativeShortArcRoundCrossingTests
{
    private const double Tolerance = 1e-8;

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_prepare_the_original_five_guides_and_keep_the_crossing_on_the_arc(bool reverse)
    {
        var (body, guides, row) = await ReadNativeRim();
        var source = JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(body));
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(body.Faces.Length).IsEqualTo(7);
        await Assert.That(body.GetVolume(1e-9)).IsEqualTo(7400 + 250 * Math.PI).Within(1e-9);
        if (reverse)
            Array.Reverse(guides);

        var selection = guides.Select(guide => new BrepEdgeRound(guide, 8)).ToArray();
        await Assert.That(ExactRoundBuilder.TryPrepareShortArcRoundCrossing(body, selection, Tolerance, default, out var prepared)).IsTrue();
        var proof = prepared ?? throw new InvalidOperationException("The bounded native circular crossing must prepare.");
        await Assert.That(proof.Arms.Select(arm => arm.Guide.Index).SequenceEqual([3, 4, 0, 1, 2])).IsTrue();
        await Assert.That(proof.Arms.Select(arm => arm.Wall.Index).SequenceEqual([5, 1, 2, 3, 4])).IsTrue();
        await Assert.That((proof.Cap.Index, proof.Floor.Index)).IsEqualTo((0, 6));
        await Assert.That(proof.GuideRadius).IsEqualTo(10d).Within(2 * (Math.BitIncrement(10d) - 10));
        await Assert.That(proof.GuideHeight).IsEqualTo(10d);
        await Assert.That(proof.Arc.Centerline.Circle.Radius).IsEqualTo(2d).Within(Tolerance);
        await Assert.That(proof.Arc.Section.Circle.Radius).IsEqualTo(8d);
        await Assert.That(proof.Arms[0].Straight).IsNull();
        var sloping = proof.Arms[1].Straight ?? throw new InvalidOperationException("The oblique side requires its own cylinder.");
        await Assert.That(sloping.Cylinder.Radius).IsEqualTo(8d);
        await Assert.That(proof.SourceDebit).IsLessThan(1e-10);

        var expected = new Point3d(row[0], row[1], row[2]);
        var other = new Point3d(row[3], row[4], row[5]);
        var top = proof.EvaluateCrossings(Math.PI / 2);
        await Assert.That(top.OnArc.OffsetFrom(expected).Length).IsLessThan(1e-7);
        await Assert.That(top.PastArc.OffsetFrom(other).Length).IsLessThan(1e-7);
        await Assert.That(top.OnArc.OffsetFrom(other).Length).IsGreaterThan(2);
        var root = proof.EvaluateCrossings(0).OnArc;
        await Assert.That(root.OffsetFrom(new(20, 30, 2)).Length).IsLessThan(1e-10);

        for (var i = 1; i <= 16; i++)
        {
            var angle = Math.PI / 2 * (i / 16d);
            var (accepted, rejected) = proof.EvaluateCrossings(angle);
            var localSide = sloping.Cylinder.Frame.ToLocal(accepted);
            var localArc = proof.TopFrame.ToLocal(accepted);
            var q = 8 * (1 - Math.Cos(angle));
            await Assert.That(accepted.X).IsGreaterThan(20d);
            await Assert.That(rejected.X).IsLessThan(20d);
            await Assert.That(accepted.Y).IsGreaterThan(20d);
            await Assert.That(double.Hypot(localSide.X, localSide.Y)).IsEqualTo(8d).Within(1e-10);
            await Assert.That(double.Hypot(localArc.X, localArc.Y)).IsEqualTo(10 - q).Within(1e-10);
            await Assert.That(accepted.Z).IsEqualTo(2 + 8 * Math.Sin(angle)).Within(1e-10);
        }

        foreach (var arm in proof.Arms)
        {
            var guide = body.GetEdge(arm.Guide);
            var upright = body.GetEdge(arm.Upright);
            await Assert.That(guide.StartVertex == arm.OriginalCorner || guide.EndVertex == arm.OriginalCorner).IsTrue();
            await Assert.That(upright.StartVertex == arm.OriginalCorner || upright.EndVertex == arm.OriginalCorner).IsTrue();
            await Assert.That(body.GetFaceEdgeIds(arm.Wall).Contains(arm.Bottom)).IsTrue();
            await Assert.That(body.GetFaceEdgeIds(proof.Floor).Contains(arm.Bottom)).IsTrue();
            await Assert.That(body.TryBoundEdgeTrimGap(arm.Upright, Tolerance, out _)).IsTrue();
        }
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(body))).IsEqualTo(source);
    }

    [Test]
    public async Task Should_decline_a_different_rim_or_a_radius_without_the_short_regular_arc()
    {
        var (body, guides, _) = await ReadNativeRim();
        var source = JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(body));
        var correct = guides.Select(guide => new BrepEdgeRound(guide, 8)).ToArray();
        var wrongRim = correct.ToArray();
        wrongRim[2] = new(Pick(body, new(20, 30, 5)), 8);
        var unequal = correct.ToArray();
        unequal[^1] = new(guides[^1], 8.01);
        foreach (var selection in new[] { correct[..^1], wrongRim, unequal,
                     guides.Select(guide => new BrepEdgeRound(guide, 2)).ToArray(),
                     guides.Select(guide => new BrepEdgeRound(guide, 10)).ToArray() })
        {
            await Assert.That(ExactRoundBuilder.TryPrepareShortArcRoundCrossing(body, selection, Tolerance, default, out var proof)).IsFalse();
            await Assert.That(proof).IsNull();
        }
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(body))).IsEqualTo(source);
    }

    private static async Task<(Brep Body, BrepEdgeId[] Guides, double[] Observations)> ReadNativeRim()
    {
        var (original, rows) = await SolidCoreReference.ReadRecord("mixed_corner_rail_predictor",
            "TEDTOOLKIT_MIXED_CORNER_RAIL_PREDICTOR_REFERENCE", "short-arc-body");
        var record = BrepConverter.FromSolidCoreRecord(original);
        BrepConverter.ValidateRecord(record);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        var half = Math.Sqrt(.5) * 10;
        Point3d[] sites = [new(15, 0, 10), new(30, 10, 10), new(20 + half, 20 + half, 10), new(10, 27, 10), new(0, 12, 10)];
        return (body, sites.Select(site => Pick(body, site)).ToArray(), rows["short-arc"]);
    }

    private static BrepEdgeId Pick(Brep body, Point3d site) => body.ClosestEdgeTo(site)?.Edge ??
        throw new InvalidOperationException("The original short-arc profile guide is missing.");
}
