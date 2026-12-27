// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays solidcore-forms/src/form_clearance/raise.rs::least_raises_are_the_smallest_that_meet_every_need.

using Row = TedToolkit.Geometry.FormTargetPull.RaiseRow;

namespace TedToolkit.Geometry.Tests;

internal sealed class FormRaiseSolverParityTests
{
    [Test]
    public async Task Should_replay_all_nine_hand_computed_raise_requests_in_authored_order()
    {
        await Check([new([(0, 1), (1, 1)], 2)], 100, 1, 1);
        await Check([new([(0, 1)], 1), new([(0, 1), (1, 1)], 3)], 100, 1.5, 1.5);
        await Check([new([(0, 1)], 2), new([(0, 1), (1, 1)], 1)], 100, 2, 0);
        await Check([new([(0, .5)], 1), new([(1, 1)], -1), new([], 5)], 100, 2, 0);
        await Check([new([(0, 1), (1, -.5)], 1), new([(1, 1)], 1)], 100, 1.5, 1);
        await Check([new([(0, 1), (1, -1)], 1)], 100, 1, 0);
        await Check([new([(0, 1), (1, .5)], 3)], 2, 2, 2);
        await Check([new([(0, 1), (1, .5)], 3)], 1, 1, 1);
        await Check([], 1, 0, 0);

        static async Task Check(Row[] rows, double cap, double first, double second)
        {
            var result = FormTargetPull.LeastRaises(rows, 2, cap);
            await Assert.That(result.Length).IsEqualTo(2);
            await Assert.That(Math.Abs(result[0] - first)).IsLessThan(1e-6);
            await Assert.That(Math.Abs(result[1] - second)).IsLessThan(1e-6);
        }
    }

    [Test]
    public async Task Should_retain_the_last_projection_when_two_requests_are_incompatible()
    {
        // A positive and a negative lift require x >= .8 and x <= .2.
        // The caller measures the returned proposal before accepting a fit.
        var up = new Row([(0, 1)], .8);
        var down = new Row([(0, -1)], -.2);
        await Assert.That(FormTargetPull.LeastRaises([up, down], 1, 1)[0]).IsEqualTo(.2).Within(1e-10);
        await Assert.That(FormTargetPull.LeastRaises([down, up], 1, 1)[0]).IsEqualTo(.8).Within(1e-10);
        await Assert.That(FormTargetPull.LeastRaises([up], 1, 0)[0]).IsEqualTo(0d);
        await Assert.That(FormTargetPull.LeastRaises([up], 0, 1).Length).IsEqualTo(0);
    }

    [Test]
    public async Task Should_stop_when_the_largest_single_update_is_exactly_the_sweep_threshold()
    {
        // The two changes to the first coordinate add up to 1.2e-9.
        // Individually neither exceeds the limit, so there is no second sweep.
        Row[] rows = [new([(0, 1)], 1e-9), new([(0, 1), (1, 1)], 1.4e-9)];
        var result = FormTargetPull.LeastRaises(rows, 2, 1);
        await Assert.That(result[0]).IsEqualTo(1.2e-9).Within(1e-22);
        await Assert.That(result[1]).IsEqualTo(.2e-9).Within(1e-22);
    }

    [Test]
    public async Task Should_distinguish_the_last_two_sweeps_of_a_blocked_request()
    {
        // The first raise saturates at .5 every sweep. The smaller one
        // continues to rise via y <- (y + w/2)/(1 + w^2), starting from
        // y1 = w/(1 + w^2). Even the final step exceeds the stop threshold.
        var result = FormTargetPull.LeastRaises([new([(0, 1), (1, .000125)], 1)], 2, .5);
        await Assert.That(result[0]).IsEqualTo(.5);
        await Assert.That(result[1]).IsEqualTo(.12506054396571828).Within(1e-10);
    }

    [Test]
    public async Task Should_skip_vanishing_or_invalid_norms_and_keep_the_original_sparse_mask()
    {
        Row[] rows =
        [
            new([(0, 1e-6)], 10), new([(1, double.NaN), (2, 2)], 1),
            new([(2, 0)], 900), new([(4, 2), (-1, 1), (6, 1)], 4)
        ];
        var result = FormTargetPull.LeastRaises(rows, 6, 5);
        await Assert.That(result.Length).IsEqualTo(6);
        for (var i = 0; i < result.Length; i++)
            await Assert.That(result[i]).IsEqualTo(i == 4 ? 2d : 0d).Within(1e-8);
        // A norm just above the cutoff is active.
        var live = FormTargetPull.LeastRaises([new([(0, Math.BitIncrement(1e-6))], 1e-6)], 1, 3);
        await Assert.That(live[0]).IsEqualTo(1d).Within(1e-12);
        // Repeated contributions count separately in the norm and the updates.
        var repeated = FormTargetPull.LeastRaises([new([(2, 1), (2, 1), (1, 1)], 3)], 3, 4);
        await Assert.That(repeated[2]).IsEqualTo(1.2).Within(1e-8);
        await Assert.That(repeated[1]).IsEqualTo(.6).Within(1e-8);
    }

    [Test]
    public async Task Should_reject_a_bad_cap_or_count_and_poll_cancellation_on_the_first_even_empty_sweep()
    {
        foreach (var cap in new[] { double.NaN, double.PositiveInfinity, -1d })
            await Assert.That(() => FormTargetPull.LeastRaises([], 2, cap)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => FormTargetPull.LeastRaises([], -1, 1)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => FormTargetPull.LeastRaises([], 0, 0, new(true))).Throws<OperationCanceledException>();
    }
}
