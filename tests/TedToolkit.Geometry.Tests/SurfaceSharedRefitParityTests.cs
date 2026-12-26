// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays SolidCore surface_cvs/edit.rs::share_knots, agree_corners and held_kept on ordered patch sets.

namespace TedToolkit.Geometry.Tests;

internal sealed class SurfaceSharedRefitParityTests
{
    private const SurfaceBoundarySides Left = SurfaceBoundarySides.MinimumU;
    private const SurfaceBoundarySides Right = SurfaceBoundarySides.MaximumU;
    private const SurfaceBoundarySides Bottom = SurfaceBoundarySides.MinimumV;
    private const SurfaceBoundarySides Top = SurfaceBoundarySides.MaximumV;

    [Test]
    public async Task Should_carry_the_held_leaders_actual_knots_across_a_reversed_and_a_swapped_axis()
    {
        // One axis runs in +V, then -U, then -V. Only the last chart has a held edge.
        // Its middle knot is one ulp above half. An intermediate domain rounds differently.
        var mid = Math.BitIncrement(.5);
        var first = Plane(0);
        var middle = Plane(1).Reparameterize(new(3, -2, 8, 1));
        // Raising a pre-existing linear kink to degree two doubles its multiplicity.
        // Insert the authored simple knot after elevation so the target space contains it.
        var last = Plane(2).ElevateDegreeV(2).InsertKnotV(mid);
        SplinePatchRefitPlan[] plans = [new(first, 1, 2, 1, 2), new(middle, 2, 1, 2, 1),
            new(last, 1, 2, 1, 2, Right)];
        SplinePatchRefitJoin[] links = [new(1, Bottom, 0, Right, true), new(1, Top, 2, Left)];
        var result = BSplineSurface.RefitSharedPatches(plans, links, 100);
        var patches = result.Surfaces ?? throw new InvalidOperationException();
        await Assert.That(patches[0].KnotsV[3]).IsEqualTo(1 - mid);
        await Assert.That(patches[1].KnotsU[3]).IsEqualTo(3 + 5 * mid);
        await Assert.That(patches[2].KnotsV[3]).IsEqualTo(mid);
        await Assert.That(patches[2].ControlPoints[^4..].SequenceEqual(last.ControlPoints[^4..])).IsTrue();
        for (var i = 0; i < 4; i++)
        {
            await Assert.That(patches[1].ControlPoints[2 * i]).IsEqualTo(patches[0].ControlPoints[7 - i]);
            await Assert.That(patches[2].ControlPoints[i]).IsEqualTo(patches[1].ControlPoints[2 * i + 1]);
        }
        for (var i = 0; i < patches.Length; i++)
            await Assert.That(result.DeviationBounds[i]).IsEqualTo(plans[i].Source.GetCertifiedDeviationBound(patches[i]));
    }

    [Test]
    public async Task Should_refuse_a_raised_held_knot_that_needs_two_slots_in_a_simple_target()
    {
        var mid = Math.BitIncrement(.5);
        var last = Plane(2).InsertKnotV(mid);
        SplinePatchRefitPlan[] plans = [new(Plane(0), 1, 2, 1, 2), new(last, 1, 2, 1, 2, Right)];
        await Assert.That(() => BSplineSurface.RefitSharedPatches(plans, [new(0, Right, 1, Left)], 100))
            .Throws<NotSupportedException>().WithMessageMatching("*hold*MaximumU*");
    }

    [Test]
    public async Task Should_install_held_corners_across_two_incident_rows_before_copying_either_seam()
    {
        // The central top-right corner reaches patch 1 via the right side and patch 2 via
        // the top. Only patch 2 has an immutable corner. Patch 1 is still copied from 0.
        SplinePatchRefitPlan[] plans = [new(Plane(0), 1, 1, 1, 1), new(Plane(1), 1, 1, 1, 1),
            new(Plane(2), 1, 1, 1, 1, Right)];
        var horizontal = new SplinePatchRefitJoin(0, Top, 2, Bottom);
        var vertical = new SplinePatchRefitJoin(0, Right, 1, Left);
        var a = BSplineSurface.RefitSharedPatches(plans, [vertical, horizontal], 100);
        var b = BSplineSurface.RefitSharedPatches(plans, [horizontal, vertical], 100);
        var first = a.Surfaces ?? throw new InvalidOperationException();
        var second = b.Surfaces ?? throw new InvalidOperationException();
        var tip = plans[2].Source.ControlPoints[2];
        await Assert.That(first[0].ControlPoints[3]).IsEqualTo(tip);
        await Assert.That(first[1].ControlPoints[1]).IsEqualTo(tip);
        await Assert.That(first[2].ControlPoints[2]).IsEqualTo(tip);
        for (var i = 0; i < 3; i++)
            await Assert.That(first[i].ControlPoints.SequenceEqual(second[i].ControlPoints)).IsTrue();
        await Assert.That(first[0].ControlPoints[0]).IsEqualTo(plans[0].Source.ControlPoints[0]);

        plans[1] = plans[1] with { Held = Top };
        await Assert.That(() => BSplineSurface.RefitSharedPatches(plans, [horizontal, vertical], 100))
            .Throws<NotSupportedException>().WithMessageMatching("*corners*");
    }

    [Test]
    public async Task Should_measure_each_installed_row_before_publishing_any_patch()
    {
        var a = Plane(0);
        var b = Plane(1);
        SplinePatchRefitPlan[] plans = [new(a, 1, 1, 1, 1), new(b, 1, 1, 1, 1)];
        SplinePatchRefitJoin[] joined = [new(0, Right, 1, Left)];
        var free = BSplineSurface.RefitSharedPatches(plans, [], .5);
        await Assert.That(free.Surfaces).IsNotNull();
        var refusal = BSplineSurface.RefitSharedPatches(plans, joined, .5);
        await Assert.That(refusal.Surfaces).IsNull();
        await Assert.That(refusal.DeviationBounds[0]).IsEqualTo(0d);
        await Assert.That(refusal.DeviationBounds[1]).IsGreaterThan(1d);
        var exact = BSplineSurface.RefitSharedPatches(plans, joined, refusal.DeviationBounds[1]);
        var accepted = exact.Surfaces ?? throw new InvalidOperationException();
        await Assert.That(exact.DeviationBounds[1]).IsEqualTo(b.GetCertifiedDeviationBound(accepted[1]));
        await Assert.That(accepted[1].ControlPoints[..2].SequenceEqual(a.ControlPoints[^2..])).IsTrue();
        await Assert.That(b.ControlPoints[0]).IsEqualTo(new Point3d(0, 0, 1));
    }

    [Test]
    public async Task Should_close_a_self_seam_and_route_the_same_corner_across_a_shared_row()
    {
        var source = Plane(0);
        var peer = Plane(1);
        SplinePatchRefitPlan[] plans = [new(source, 2, 2, 2, 2), new(peer, 2, 2, 2, 2)];
        var result = BSplineSurface.RefitSharedPatches(plans, [new(0, Top, 1, Bottom), new(0, Left, 0, Right)], 10);
        var fitted = result.Surfaces ?? throw new InvalidOperationException();
        await Assert.That(fitted[0].ControlPoints[..4].SequenceEqual(fitted[0].ControlPoints[^4..])).IsTrue();
        for (var i = 0; i < 4; i++)
            await Assert.That(fitted[1].ControlPoints[4 * i]).IsEqualTo(fitted[0].ControlPoints[4 * i + 3]);
        await Assert.That(fitted[1].ControlPoints[0]).IsEqualTo(fitted[1].ControlPoints[12]);
        await Assert.That(result.DeviationBounds[0]).IsGreaterThanOrEqualTo(1d);
    }

    [Test]
    public async Task Should_allow_a_reversed_cycle_only_on_a_symmetric_basis_and_agree_endpoints_across_it()
    {
        SplinePatchRefitPlan[] pair = [new(Plane(0), 1, 2, 1, 3), new(Plane(1), 1, 2, 1, 3)];
        var result = BSplineSurface.RefitSharedPatches(pair, [new(0, Right, 1, Left), new(1, Right, 0, Left, true)], 10);
        var fit = result.Surfaces ?? throw new InvalidOperationException();
        for (var i = 0; i < 5; i++)
        {
            await Assert.That(fit[0].ControlPoints[5 + i]).IsEqualTo(fit[1].ControlPoints[i]);
            await Assert.That(fit[0].ControlPoints[i]).IsEqualTo(fit[1].ControlPoints[9 - i]);
        }
    }

    [Test]
    public async Task Should_refuse_bit_different_held_leaders_even_if_their_knot_charts_are_nearly_equal()
    {
        var first = Plane(0).InsertKnotV(.5);
        var other = Plane(1).InsertKnotV(Math.BitIncrement(.5));
        SplinePatchRefitPlan[] pair = [new(first, 1, 1, 1, 2, Left), new(other, 1, 1, 1, 2, Right)];
        SplinePatchRefitJoin[] joins = [new(0, Right, 1, Left)];
        await Assert.That(() => BSplineSurface.RefitSharedPatches(pair, joins, 10)).Throws<NotSupportedException>()
            .WithMessageMatching("*shared spans*");
        pair[1] = pair[1] with { Held = SurfaceBoundarySides.None, SpansV = 1 };
        await Assert.That(() => BSplineSurface.RefitSharedPatches(pair, joins, 10)).Throws<NotSupportedException>();
        pair[1] = pair[1] with { SpansV = 2, DegreeV = 2 };
        await Assert.That(() => BSplineSurface.RefitSharedPatches(pair, joins, 10)).Throws<NotSupportedException>();
    }

    [Test]
    public async Task Should_reject_duplicate_sides_held_joins_and_adjacent_or_flipped_self_seams()
    {
        SplinePatchRefitPlan[] pair = [new(Plane(0), 2, 2, 1, 1, Bottom), new(Plane(1), 2, 2, 1, 1)];
        SplinePatchRefitJoin[] invalid = [new(0, Bottom, 1, Top), new(0, Top, 0, Right), new(1, Top, 1, Bottom, true)];
        foreach (var join in invalid)
            await Assert.That(() => BSplineSurface.RefitSharedPatches(pair, [join], 10)).Throws<ArgumentException>();
        await Assert.That(() => BSplineSurface.RefitSharedPatches(pair, [new(0, Left, 1, Right), new(0, Left, 1, Left)], 10))
            .Throws<ArgumentException>();
        await Assert.That(() => BSplineSurface.RefitSharedPatches(pair, [new(0, Left, 2, Right)], 10))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => BSplineSurface.RefitSharedPatches(pair, [], 10, new(true))).Throws<OperationCanceledException>();
    }

    [Test]
    public async Task Should_limit_each_aggregate_before_fitting_even_when_the_individual_charts_fit()
    {
        // 5 × 1021² samples and, separately, 5 × 244² × 16 certificate controls.
        var large = Enumerable.Repeat(new SplinePatchRefitPlan(Plane(0), 1, 1, 254, 254), 5).ToArray();
        await Assert.That(() => BSplineSurface.RefitSharedPatches(large, [], 1)).Throws<ArgumentException>()
            .WithMessageMatching("*shared sample*");
        var cuts = Enumerable.Range(1, 243).Select(i => i / 244d).ToArray();
        var support = Plane(0).ElevateDegreeU(3).ElevateDegreeV(3).InsertKnotsU(cuts).InsertKnotsV(cuts);
        var dense = Enumerable.Repeat(new SplinePatchRefitPlan(support, 1, 1, 1, 1), 5).ToArray();
        await Assert.That(() => BSplineSurface.RefitSharedPatches(dense, [], 1)).Throws<ArgumentException>()
            .WithMessageMatching("*shared certificate*");
    }

    private static BSplineSurface Plane(double z) => new(1, 1,
        [new(0, 0, z), new(0, 1, z), new(1, 0, z), new(1, 1, z)], [0, 0, 1, 1], [0, 0, 1, 1]);
}
