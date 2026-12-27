// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Uses engine/src/cmd/forms_prototype.rs::tests::{smooth_sheet,
// smooth_moves_the_mirror_side_alike_and_scales_by_weight,circular_poles_slide_along_the_axis_and_misfitting_counts_are_refused}
// and feature-forms/src/symmetry.rs::constrain to exercise a four-step partner cycle.

namespace TedToolkit.Geometry.Tests;

internal sealed class FormCircularSmoothParityTests
{
    [Test]
    public async Task Should_share_only_one_forward_step_before_the_simultaneous_stencil_and_constrain_all_four_afterwards()
    {
        var (panel, turn) = Sheet(6, 0);
        var west = At(panel.Controls, -10, 0);
        var axis = At(panel.Controls, 0, 0);
        var orbit = turn.GetOrbit(west);
        await Assert.That(orbit.Length).IsEqualTo(4);
        await Assert.That(turn.Partners[axis]).IsEqualTo(axis);

        // All four axial neighbours start at z=6. The first pass lowers
        // only the west and its positive partner to zero and raises the
        // centre to 6. The untouched two still contribute on the next pass.
        await Assert.That(turn.TryFitSmoothSelection(panel, [west, axis], 1, false, out var fitted,
            strength: 1, iterations: 2)).IsTrue();
        await Assert.That(fitted.Select(m => m.Index).SequenceEqual(orbit.Append(axis).Order())).IsTrue();
        foreach (var id in orbit)
            await Near(Changed(fitted, id), panel.Controls[id] with { Z = 1.5 });
        await Near(Changed(fitted, axis), new(0, 0, 3));
        await Assert.That(panel.Controls[west].Z).IsEqualTo(6d);
        await Assert.That(panel.Controls[axis].Z).IsEqualTo(0d);

        // Dropping a frozen centre before the two steps would have left
        // both western stations at zero on the second step.
        await Assert.That(turn.TryFitSmoothSelection(panel, [west, axis], 1, false, out var held,
            strength: 1, iterations: 2, frozen: [axis])).IsTrue();
        await Assert.That(held.Length).IsEqualTo(4);
        foreach (var id in orbit)
            await Near(Changed(held, id), panel.Controls[id] with { Z = 1.5 });
    }

    [Test]
    public async Task Should_read_original_weights_from_the_sorted_snapshot_and_updated_destination_weights_from_the_live_map()
    {
        var (panel, turn) = Sheet(6, 0);
        var first = turn.GetOrbit(At(panel.Controls, -10, 0)).Min();
        var second = turn.Partners[first];
        var third = turn.Partners[second];
        var fourth = turn.Partners[third];
        // first→second shares 1. The original second→third still shares .25.
        // The three authored stations reach 0,4.5,4.5. Constraining their
        // mean gives z=3 in all sectors. The fourth is not a fourth vote.
        await Assert.That(turn.TryFitSmoothSelection(panel, [second, first], 0, false, out var forward,
            [.25, 1], strength: 1)).IsTrue();
        await Assert.That(turn.TryFitSmoothSelection(panel, [first, second], 0, false, out var reverse,
            [1, .25], strength: 1)).IsTrue();
        await Assert.That(forward.SequenceEqual(reverse)).IsTrue();
        await Assert.That(forward.Length).IsEqualTo(4);
        foreach (var id in new[] { first, second, third, fourth })
            await Near(Changed(forward, id), panel.Controls[id] with { Z = 3 });

        // Include the predecessor as the second authored pick. Its original
        // weight raises the earliest station again when that pick is visited.
        await Assert.That(turn.TryFitSmoothSelection(panel, [first, fourth], 1, false, out var backward,
            [.25, 1], strength: 1)).IsTrue();
        foreach (var id in new[] { first, second, third, fourth })
            await Near(Changed(backward, id), panel.Controls[id] with { Z = 1.5 });
    }

    [Test]
    public async Task Should_fit_the_full_limit_orbit_and_project_a_single_fixed_control_back_to_the_axis()
    {
        var (panel, turn) = Sheet(0, 6);
        var axis = At(panel.Controls, 0, 0);
        var selected = At(panel.Controls, -10, 0);
        // Smooth of one lifted limit station sends it from 6×4/9 to 6×1/9.
        // The inverse weight 9/4 puts its sole control at z=1.5.
        await Assert.That(turn.TryFitSmoothSelection(panel, [axis], 1, true, out var single, strength: 1)).IsTrue();
        await Assert.That(single.Single().Index).IsEqualTo(axis);
        await Near(single[0].Position, new(0, 0, 1.5));

        // The axis bump lifts the four neighbouring limits to 6/9. Each
        // sees (6×4/9 + 2×6/36 + 0)/4 = .75. All four orbit members must
        // be included before the inverse is read.
        await Assert.That(turn.TryFitSmoothSelection(panel, [selected], 1, true, out var stations, strength: 1)).IsTrue();
        await Assert.That(stations.Length).IsEqualTo(4);
        var points = panel.Controls.ToArray();
        foreach (var move in stations)
            points[move.Index] = move.Position;
        var final = new FormControlCage3d(points, panel.Faces);
        if (!CatmullClarkSubdivision3d.TryEvaluateLimitVertices(final, out var visible))
            throw new InvalidOperationException("No fitted preview.");
        foreach (var id in turn.GetOrbit(selected))
            await Assert.That(visible[id].Z).IsEqualTo(.75).Within(1e-9);
        await Assert.That(final.Controls[axis]).IsEqualTo(panel.Controls[axis]);
    }

    [Test]
    public async Task Should_refuse_invalid_picks_partial_holds_wrong_bindings_and_asymmetric_sharpness_without_an_edit()
    {
        var (panel, turn) = Sheet(6, 0);
        var left = At(panel.Controls, -10, 0);
        var orbit = turn.GetOrbit(left);
        await Assert.That(turn.TryFitSmoothSelection(panel, [left, left], 0, false, out _, [1, .5])).IsFalse();
        await Assert.That(turn.TryFitSmoothSelection(panel, [left, orbit[1]], 0, true, out _, [1, double.NaN])).IsFalse();
        await Assert.That(turn.TryFitSmoothSelection(panel, [], 0, false, out _, [1])).IsFalse();
        await Assert.That(turn.TryFitSmoothSelection(panel, [left], 0, false, out _, [0])).IsFalse();
        await Assert.That(turn.TryFitSmoothSelection(panel, [left], 0, false, out _, frozen: [left])).IsFalse();
        await Assert.That(turn.TryFitSmoothSelection(panel, [left], 0, false, out var held, frozen: orbit)).IsFalse();
        await Assert.That(held.Length).IsEqualTo(0);
        await Assert.That(turn.TryFitSmoothSelection(panel, [left], 0, true, out _, iterations: 101)).IsFalse();
        var corners = new double[panel.Controls.Length];
        corners[left] = 2;
        await Assert.That(turn.TryFitSmoothSelection(panel, [left], 0, true, out _, cornerSharpness: corners)).IsFalse();
        foreach (var id in orbit)
            corners[id] = 2;
        await Assert.That(turn.TryFitSmoothSelection(panel, [left], 0, false, out _, cornerSharpness: corners)).IsFalse();
        var axis = At(panel.Controls, 0, 0);
        await Assert.That(turn.TryFitSmoothSelection(panel, [left], 0, false, out _,
            creases: [new(new(axis, left), 2)])).IsFalse();
        var skewed = panel.Controls.ToArray();
        skewed[left] = skewed[left] with { Z = 9 };
        var broken = new FormControlCage3d(skewed, panel.Faces);
        await Assert.That(turn.TryFitSmoothSelection(broken, [left], 0, false, out var stale)).IsFalse();
        await Assert.That(stale.Length).IsEqualTo(0);
    }

    private static (FormControlCage3d Panel, FormCircularSymmetry3d Turn) Sheet(double side, double centre)
    {
        if (!FormControlCage3d.TryCreatePrimitive(FormCagePrimitive.Plane, new(new(40, 40, 1), (4, 4, 1)), out var sheet))
            throw new InvalidOperationException("Missing sheet.");
        var points = sheet.Controls.ToArray();
        for (var i = 0; i < points.Length; i++)
        {
            var q = points[i];
            if (Math.Abs(q.X) + Math.Abs(q.Y) == 10)
                points[i] = q with { Z = side };
            else if (q.X == 0 && q.Y == 0)
                points[i] = q with { Z = centre };
        }
        var grid = new FormControlCage3d(points, sheet.Faces);
        return FormCircularSymmetry3d.TryDerive(grid, default, new(0, 0, 1), 4, out var turn)
            ? (grid, turn) : throw new InvalidOperationException("No quarter turn.");
    }

    private static int At(ReadOnlySpan<Point3d> points, int x, int y)
    {
        for (var i = 0; i < points.Length; i++)
            if (points[i].X == x && points[i].Y == y)
                return i;
        throw new InvalidOperationException("Missing control.");
    }

    private static Point3d Changed(FormControlMove[] moves, int index) => moves.Single(m => m.Index == index).Position;

    private static async Task Near(Point3d actual, Point3d target) =>
        await Assert.That(actual.OffsetFrom(target).Length).IsLessThan(1e-9);
}
