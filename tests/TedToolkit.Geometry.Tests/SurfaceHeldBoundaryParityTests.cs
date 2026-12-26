// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays SolidCore's nurbs/srf_rebuild.rs::tests on holding rows and carrying knots.

namespace TedToolkit.Geometry.Tests;

internal sealed class SurfaceHeldBoundaryParityTests
{
    [Test]
    public async Task Should_hold_a_cubic_only_in_a_space_that_contains_its_knots()
    {
        var patch = Bent();
        var side = SurfaceBoundarySides.MinimumU;
        double[] cubic = [1, 1, 1, 1, 2.5, 4, 4, 4, 4];
        var held = patch.GetHeldBoundary(side, 3, cubic) ?? throw new InvalidOperationException();
        await Assert.That(held.ControlPoints.Length).IsEqualTo(5);
        await Assert.That(held.ControlPoints[0]).IsEqualTo(patch.ControlPoints[0]);
        await Assert.That(held.ControlPoints[^1]).IsEqualTo(patch.ControlPoints[3]);
        await Assert.That(held.Knots.SequenceEqual(cubic)).IsTrue();
        await Assert.That(patch.GetHeldBoundary(side, 2, [1, 1, 1, 2.5, 4, 4, 4])).IsNull();
        await Assert.That(patch.GetHeldBoundary(side, 3, [0, 0, 0, 0, 2, 2, 2, 2])).IsNull();

        var refined = patch.InsertKnotV(2.5);
        await Assert.That(refined.GetHeldBoundary(side, 3, [1, 1, 1, 1, 2, 3, 4, 4, 4, 4])).IsNull();
        // At degree four the elevated row needs two copies at 2.5.
        await Assert.That(refined.GetHeldBoundary(side, 4, [1, 1, 1, 1, 1, 2.5, 4, 4, 4, 4, 4])).IsNull();
        var tooHigh = Enumerable.Repeat(1d, 19).Concat(Enumerable.Repeat(4d, 19)).ToArray();
        await Assert.That(refined.GetHeldBoundary(side, 18, tooHigh)).IsNull();
    }

    [Test]
    [Arguments(SurfaceBoundarySides.MinimumU)]
    [Arguments(SurfaceBoundarySides.MaximumU)]
    [Arguments(SurfaceBoundarySides.MinimumV)]
    [Arguments(SurfaceBoundarySides.MaximumV)]
    public async Task Should_return_exactly_the_row_of_the_whole_raised_and_refined_surface(SurfaceBoundarySides side)
    {
        var patch = Bent().InsertKnotV(2.5).InsertKnotU(1);
        var fixedU = side is SurfaceBoundarySides.MinimumU or SurfaceBoundarySides.MaximumU;
        var raised = fixedU ? patch.ElevateDegreeV(5).InsertKnotV(3.25) : patch.ElevateDegreeU(5).InsertKnotU(.5);
        var knots = (fixedU ? raised.KnotsV : raised.KnotsU).ToArray();
        var held = patch.GetHeldBoundary(side, 5, knots) ?? throw new InvalidOperationException();
        await Assert.That(held.Knots.SequenceEqual(knots)).IsTrue();
        var count = fixedU ? raised.ControlPointCountV : raised.ControlPointCountU;
        var step = fixedU ? 1 : raised.ControlPointCountV;
        var first = side is SurfaceBoundarySides.MinimumU or SurfaceBoundarySides.MinimumV ? 0 :
            raised.ControlPoints.Length - 1 - (count - 1) * step;
        await Assert.That(held.ControlPoints.Length).IsEqualTo(count);
        for (var i = 0; i < count; i++)
            await Assert.That(held.ControlPoints[i]).IsEqualTo(raised.ControlPoints[first + i * step]);
    }

    [Test]
    public async Task Should_preserve_the_original_knot_when_only_a_rounded_slot_is_available()
    {
        var own = Math.BitIncrement(2.5);
        var patch = Bent().InsertKnotV(own);
        double[] target = [1, 1, 1, 1, 1.75, 2.5, 3.25, 4, 4, 4, 4];
        var held = patch.GetHeldBoundary(SurfaceBoundarySides.MaximumU, 3, target) ?? throw new InvalidOperationException();
        var expected = patch.InsertKnotsV([1.75, 3.25]);
        await Assert.That(held.Knots[5]).IsEqualTo(own);
        await Assert.That(held.Knots.SequenceEqual(expected.KnotsV)).IsTrue();
        await Assert.That(held.ControlPoints.SequenceEqual(expected.ControlPoints[^7..])).IsTrue();
    }

    [Test]
    public async Task Should_reserve_exact_slots_first_even_inside_the_rounding_window()
    {
        var a = Math.BitIncrement(1d);
        var b = Math.BitIncrement(a);
        var c = Math.BitIncrement(b);
        double[] knots = [1, 1, a, b, c, c];
        Point3d[] grid = [default, new(0, 1, 0), new(0, 2, 0), new(0, 3, 0),
            new(1, 0, 0), new(1, 1, 1), new(1, 2, 2), new(1, 3, 3)];
        var patch = new BSplineSurface(1, 1, grid, [0, 0, 1, 1], knots);
        var held = patch.GetHeldBoundary(SurfaceBoundarySides.MinimumU, 1, knots) ?? throw new InvalidOperationException();
        await Assert.That(held.Knots.SequenceEqual(knots)).IsTrue();
        await Assert.That(held.ControlPoints.SequenceEqual(grid.AsSpan(0, 4))).IsTrue();
    }

    [Test]
    public async Task Should_place_rounded_knots_in_order_across_all_slots_and_respect_multiplicity()
    {
        var y = Math.BitIncrement(2.5);
        var x = Math.BitIncrement(y);
        var z = Math.BitIncrement(x);
        var patch = Bent();
        var side = SurfaceBoundarySides.MinimumU;
        foreach (var count in new[] { 1, 2 })
        {
            var own = patch.InsertKnotV(x, count);
            var held = own.GetHeldBoundary(side, 3, count == 1 ? Target(2.5, y) : Target(2.5, y, y))
                ?? throw new InvalidOperationException();
            var expected = own.InsertKnotV(2.5);
            await Assert.That(held.Knots.SequenceEqual(expected.KnotsV)).IsTrue();
            await Assert.That(held.ControlPoints.SequenceEqual(expected.ControlPoints[..held.ControlPoints.Length])).IsTrue();
        }

        var pair = patch.InsertKnotsV([x, z]);
        var both = pair.GetHeldBoundary(side, 3, Target(2.5, y)) ?? throw new InvalidOperationException();
        await Assert.That(both.Knots.SequenceEqual(pair.KnotsV)).IsTrue();
        await Assert.That(both.ControlPoints.SequenceEqual(pair.ControlPoints[..6])).IsTrue();
        await Assert.That(pair.GetHeldBoundary(side, 3, Target(2.5, 3.25))).IsNull();
        await Assert.That(patch.InsertKnotV(x, 2).GetHeldBoundary(side, 3, Target(2.5, y))).IsNull();
        await Assert.That(patch.InsertKnotV(x, 2).GetHeldBoundary(side, 3, Target(x, z, z))).IsNull();

        static double[] Target(params double[] inner) => [1, 1, 1, 1, .. inner, 4, 4, 4, 4];
    }

    [Test]
    public async Task Should_reject_weighted_and_unclamped_supports_across_the_requested_boundary()
    {
        var patch = Bent();
        var weighted = new BSplineSurface(3, 3, patch.ControlPoints, patch.KnotsU, patch.KnotsV,
            Enumerable.Repeat(1d, 16).ToArray());
        var unclamped = BSplineSurface.CreateUnclamped(2, 1,
            [default, new(0, 1, 0), new(2, 0, 0), new(2, 1, 0), new(4, 0, 0), new(4, 1, 0), new(6, 0, 0), new(6, 1, 0)],
            [-2, -1, 0, 1, 2, 3, 4], [0, 0, 1, 1]);
        await Assert.That(() => weighted.GetHeldBoundary(SurfaceBoundarySides.MinimumU, 3, patch.KnotsV))
            .Throws<ArgumentException>();
        await Assert.That(() => unclamped.GetHeldBoundary(SurfaceBoundarySides.MinimumU, 1, [0, 0, 1, 1]))
            .Throws<ArgumentException>();
        await Assert.That(() => patch.GetHeldBoundary(SurfaceBoundarySides.All, 3, patch.KnotsV))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => patch.GetHeldBoundary(SurfaceBoundarySides.MinimumU, 3, [0, 1, 1, 1, 4, 4, 4, 4]))
            .Throws<ArgumentException>();
    }

    [Test]
    public async Task Should_carry_boundary_knots_without_losing_a_span_or_breaking_a_repeat()
    {
        double[] source = [0, 0, 0, .25, .5, 1, 1, 1];
        double[] target = [2, 2, 2, 2.5, 3, 6, 6, 6];
        var forward = BSplineSurface.CarryBoundaryKnots(source, target, false) ?? throw new InvalidOperationException();
        var backward = BSplineSurface.CarryBoundaryKnots(source, target, true) ?? throw new InvalidOperationException();
        await Assert.That(forward.AsSpan().SequenceEqual([2, 2, 2, 3, 4, 6, 6, 6])).IsTrue();
        await Assert.That(backward.AsSpan().SequenceEqual([2, 2, 2, 4, 5, 6, 6, 6])).IsTrue();
        await Assert.That(BSplineSurface.BoundaryKnotsMatch(backward, source, true)).IsTrue();
        forward[3] += 1e-6;
        await Assert.That(BSplineSurface.BoundaryKnotsMatch(forward, source, false)).IsFalse();
        var mid = Math.BitIncrement(1d);
        double[] shortBox = [1, 1, mid, Math.BitIncrement(mid), Math.BitIncrement(mid)];
        foreach (var reversed in new[] { false, true })
            await Assert.That(BSplineSurface.CarryBoundaryKnots([0, 0, .25, 1, 1], shortBox, reversed)).IsNull();
        await Assert.That(() => BSplineSurface.CarryBoundaryKnots(source, target[1..], false)).Throws<ArgumentException>();
    }

    private static BSplineSurface Bent()
    {
        var controls = new Point3d[16];
        for (var i = 0; i < 4; i++)
            for (var j = 0; j < 4; j++)
                controls[4 * i + j] = new(i, j, (i - 1.5) * (j - 1.5) * .25 + (i == 1 && j == 2 ? .5 : 0));
        return new BSplineSurface(3, 3, controls, [0, 0, 0, 0, 2, 2, 2, 2], [1, 1, 1, 1, 4, 4, 4, 4]);
    }
}
