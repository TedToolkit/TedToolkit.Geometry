// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// SolidCore #33651, pin 0c742e1: crates/solidcore/tests/kernel_cases/fillets/1008-fillet-tray-floor-and-three-of-four-corners.json
// SHA-256 227394522575F603FCD4CA534295D2E7B1F23BA9CEB828FF45DAA27CA4CF9FF4
// SolidCraft tests/kernel-cases/fillets/1008-fillet-tray-floor-and-three-of-four-corners/recipe.json supplies the cut.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class TrayFilletVolumeParityTests
{
    [Test]
    public async Task Should_round_the_floor_and_three_uprights_and_leave_the_fourth_upright_sharp()
    {
        const double tolerance = 1e-8;
        var stock = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(0, -100, 0)), 100, 100, 50);
        var tool = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(5, -95, 5)), 90, 90, 46);
        var tray = BrepOperations.Boolean(BrepConverter.ToRecordWithRadialUses(stock),
            BrepConverter.ToRecordWithRadialUses(tool), BrepBooleanOperation.Difference)
            ?? throw new InvalidOperationException("The open rectangular tray must subtract cleanly.");
        var source = BrepConverter.ToKernel(tray, validateTopology: true);
        await Assert.That(source.GetVolume(tolerance)).IsEqualTo(135500d).Within(1e-6);

        // Keep the original pick order. The upright at (95, -95) stays sharp.
        Point3d[] picks =
        [
            new(5, -50, 5), new(50, -95, 5), new(95, -50, 5), new(50, -5, 5),
            new(95, -5, 27.5), new(5, -5, 27.5), new(5, -95, 27.5),
        ];
        var rounds = Array.ConvertAll(picks, point => new BrepEdgeRound(source.ClosestEdgeTo(point)?.Edge ??
            throw new InvalidOperationException($"Missing tray guide at {point}."), 10));
        await Assert.That(rounds.Select(round => round.Edge).Distinct().Count()).IsEqualTo(7);

        for (var i = 0; i < rounds.Length; i++)
        {
            var guide = source.GetEdge(rounds[i].Edge);
            await Assert.That(guide.Curve.Evaluate(guide.Interval.Midpoint).OffsetFrom(picks[i]).Length)
                .IsLessThanOrEqualTo(tolerance);
        }

        if (!BrepOperations.TryRoundSelectedEdges(tray, rounds, out var rounded, out _))
            throw new InvalidOperationException("The four floor guides and three uprights must accept a single R10 round.");
        rounded.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(rounded, validateTopology: true);
        var full = result.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(full.IsValid).IsTrue().Because(string.Join(" | ", full.Findings));
        await Assert.That(result.IsManifoldSolid).IsTrue();
        await Assert.That(result.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(result.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((result.Faces.Length, result.Edges.Length, result.Vertices.Length)).IsEqualTo((21, 44, 26));
        var bounds = result.GetBounds(BrepBoundsMode.Tight, tolerance);
        await Assert.That(bounds.Min.OffsetFrom(new(0, -100, 0)).Length).IsLessThanOrEqualTo(1e-6);
        await Assert.That(bounds.Max.OffsetFrom(new(100, 0, 50)).Length).IsLessThanOrEqualTo(1e-6);

        var remaining = result.ClosestEdgeTo(new(95, -95, 27.5))?.Edge
            ?? throw new InvalidOperationException("The sharp upright must survive above the mitre.");
        var upright = result.GetEdge(remaining);
        var low = upright.Curve.Evaluate(upright.Interval.Min);
        var high = upright.Curve.Evaluate(upright.Interval.Max);
        if (low.Z > high.Z)
            (low, high) = (high, low);
        await Assert.That(low.OffsetFrom(new(95, -95, 15)).Length).IsLessThanOrEqualTo(1e-6);
        await Assert.That(high.OffsetFrom(new(95, -95, 50)).Length).IsLessThanOrEqualTo(1e-6);

        // The sharp corner contributes 2 to the perimeter derivative in place of
        // another quarter circle. The corrected analytic volume is the oracle.
        // A relative 1e-9 check also distinguishes the previous four-arc estimate.
        const double expected = 145524.7077157;
        var volume = result.GetVolume(tolerance);
        await Assert.That(volume).IsEqualTo(expected).Within(expected * 1e-9);
        await Assert.That(volume).IsEqualTo(145524.7077148922).Within(expected * 1e-9);
        const double area = 54083.18530720777;
        await Assert.That(result.GetSurfaceArea(tolerance)).IsEqualTo(area).Within(area * 1e-9);
    }
}
