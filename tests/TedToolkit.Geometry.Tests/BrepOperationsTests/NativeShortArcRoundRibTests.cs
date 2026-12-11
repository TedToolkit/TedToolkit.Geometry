// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Certifies the paired parameter curves on the selected crossing of SolidCore #17511.

using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class NativeShortArcRoundRibTests
{
    private const double Tolerance = 1e-8;

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_fit_the_same_retained_algebraic_crossing_on_both_rounds(bool reverse)
    {
        var (geometry, native, past) = await ReadNativeProof(reverse);
        await Assert.That(ExactRoundBuilder.TryFitShortArcRoundRib(geometry, native, reverse, Tolerance, default, out var fitted))
            .IsTrue();
        var rib = fitted ?? throw new InvalidOperationException("The retained short-arc branch needs a spatial and two UV curves.");
        await Assert.That(rib.Spatial.Knots.SequenceEqual(rib.TorusParameters.Knots)).IsTrue();
        await Assert.That(rib.Spatial.Knots.SequenceEqual(rib.CylinderParameters.Knots)).IsTrue();
        await Assert.That(rib.Spatial.ControlPoints.Length).IsLessThan(1538);
        await Assert.That(rib.LocusDeviation).IsLessThanOrEqualTo(Tolerance / 16);
        await Assert.That(rib.TorusLift).IsLessThanOrEqualTo(Tolerance / 2);
        await Assert.That(rib.CylinderLift).IsLessThanOrEqualTo(Tolerance / 2);

        var cap = rib.Spatial.Evaluate(reverse ? 0 : 1);
        var bottom = rib.Spatial.Evaluate(reverse ? 1 : 0);
        await Assert.That(cap.OffsetFrom(native).Length).IsLessThan(1e-7);
        await Assert.That(cap.OffsetFrom(past).Length).IsGreaterThan(2);
        await Assert.That(bottom.OffsetFrom(new(20, 30, 2)).Length).IsLessThan(Tolerance / 16);
        var side = geometry.Arms[1].Straight ?? throw new InvalidOperationException("The bent corner must connect to the straight side.");
        for (var i = 0; i <= 16; i++)
        {
            var t = i / 16d;
            var clock = reverse ? 1 - t : t;
            var world = rib.Spatial.Evaluate(clock);
            var theta = ConicSplineForm.AngleAtParameter(t);
            var target = geometry.EvaluateCrossings(theta).OnArc;
            var torusUv = rib.TorusParameters.Evaluate(clock);
            var sideUv = rib.CylinderParameters.Evaluate(clock);
            await Assert.That(world.OffsetFrom(target).Length).IsLessThan(Tolerance / 8);
            await Assert.That(world.OffsetFrom(geometry.Arc.Surface.Evaluate(torusUv.X, torusUv.Y)).Length).IsLessThan(Tolerance / 2);
            await Assert.That(world.OffsetFrom(side.Surface.Evaluate(sideUv.X, sideUv.Y)).Length).IsLessThan(Tolerance / 2);
            await Assert.That(torusUv.Y).IsEqualTo(1 - t).Within(1e-14);
            await Assert.That(sideUv.Y).IsEqualTo(torusUv.Y).Within(1e-14);
        }
    }

    [Test]
    public async Task Should_refuse_the_other_actual_intersection_and_a_mismatched_chart_clock()
    {
        var (geometry, native, past) = await ReadNativeProof(false);
        await Assert.That(ExactRoundBuilder.TryFitShortArcRoundRib(geometry, past, reverse: false, Tolerance, default, out var wrong))
            .IsFalse();
        await Assert.That(wrong).IsNull();
        await Assert.That(ExactRoundBuilder.TryFitShortArcRoundRib(geometry, native, reverse: false, Tolerance, default, out var fitted))
            .IsTrue();
        var rib = fitted ?? throw new InvalidOperationException("The original branch must fit before comparing chart directions.");
        var paired = rib.Spatial.TryBoundLiftGap(rib.TorusParameters.Reverse(), geometry.Arc.Surface, out var wrongLift,
            resolution: Tolerance / 16, sufficientBound: Tolerance);
        await Assert.That(!paired || wrongLift > Tolerance).IsTrue();
    }

    private static async Task<(ExactRoundBuilder.ShortArcRoundCrossing Geometry, Point3d Native, Point3d Past)> ReadNativeProof(bool reverse)
    {
        var (original, rows) = await SolidCoreReference.ReadRecord("mixed_corner_rail_predictor",
            "TEDTOOLKIT_MIXED_CORNER_RAIL_PREDICTOR_REFERENCE", "short-arc-body");
        var record = BrepConverter.FromSolidCoreRecord(original);
        BrepConverter.ValidateRecord(record);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        var half = Math.Sqrt(.5) * 10;
        Point3d[] sites = [new(15, 0, 10), new(30, 10, 10), new(20 + half, 20 + half, 10), new(10, 27, 10), new(0, 12, 10)];
        if (reverse)
            Array.Reverse(sites);
        var selected = sites.Select(site => new BrepEdgeRound(body.ClosestEdgeTo(site)?.Edge ??
            throw new InvalidOperationException("The stock must retain all five guides."), 8)).ToArray();
        if (!ExactRoundBuilder.TryPrepareShortArcRoundCrossing(body, selected, Tolerance, default, out var geometry))
            throw new InvalidOperationException("The original preparation is needed for the paired-rib proof.");
        var row = rows["short-arc"];
        return (geometry, new(row[0], row[1], row[2]), new(row[3], row[4], row[5]));
    }
}
