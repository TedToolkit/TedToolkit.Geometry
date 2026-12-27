// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays engine/src/cmd/forms_prototype.rs::smooth_moves_the_mirror_side_alike_and_scales_by_weight,
// engine/src/forms_prototype.rs::{set_hierarchical,adopt_hierarchy} and feature-forms/src/symmetry.rs::constrain.

namespace TedToolkit.Geometry.Tests;

internal sealed class FormLevelSmoothFitParityTests
{
    private static readonly Plane3d Plane = new(default, new(1, 0, 0));

    [Test]
    public async Task Should_move_the_two_sides_to_the_joint_second_step_on_their_birth_level()
    {
        var panel = Panel();
        var left = At(panel.Controls, -10, 0);
        var centre = At(panel.Controls, 0, 0);
        var right = At(panel.Controls, 10, 0);
        FormCageLevel[] initial = [new([new(left, new(0, 0, 6)), new(right, new(0, 0, 6))]), default];
        FormFaceRefinement[] plan = [new(Root(panel, 10, 10), 2, 2), new(Root(panel, -20, 10), 2, 2)];
        var before = Replay(panel, initial);
        var map = Pairs(before.Controls.AsSpan());
        await Assert.That(before.Controls[left].Z).IsEqualTo(3.375);
        await Assert.That(before.Controls[centre].Z).IsEqualTo(1.125);
        await Assert.That(map[left]).IsEqualTo(right);
        await Assert.That(panel.TryFitRefinedSmoothSelection(plan, initial, [left, centre], 3, false, Plane, map,
            out var result, strength: 1, iterations: 2)).IsTrue();

        // Both side stations read the pre-step centre 1.125, reaching .5625
        // while the centre rises to 1.78125. The next step sees those values.
        var edited = Replay(panel, result.AsSpan());
        await Assert.That(edited.Controls[left].Z).IsEqualTo(.7265625).Within(1e-10);
        await Assert.That(edited.Controls[right].Z).IsEqualTo(.7265625).Within(1e-10);
        await Assert.That(edited.Controls[centre].Z).IsEqualTo(.375).Within(1e-10);
        await Assert.That(result[0].Details.Length).IsEqualTo(3);
        await Assert.That(result[1].Details.IsDefaultOrEmpty).IsTrue();
        await Assert.That(initial[0].Details[0].Offset.Z).IsEqualTo(6d);
    }

    [Test]
    public async Task Should_average_the_discrepant_displayed_pair_before_solving_either_space()
    {
        var panel = Panel();
        var (splits, map, left, right) = SplitPair(panel);
        // Two saved stations can differ inside the pin's 2e−6 partner tolerance.
        // At unit weight a half step leaves the two initial 6 mm details at
        // 3 and 3.0000005. Replaying unconstrained would leave that gap.
        FormCageLevel[] initial = [default, new([new(left, new(0, 0, 6)), new(right, new(0, 0, 6.000001))])];
        foreach (var surface in new[] { false, true })
        {
            await Assert.That(panel.TryFitRefinedSmoothSelection(splits, initial, [right, left], 1, surface, Plane, map,
                out var edited, [1, .5])).IsTrue();
            var actual = Replay(panel, edited.AsSpan());
            var station = actual.Controls.ToArray();
            if (surface && !CatmullClarkSubdivision3d.TryEvaluateLimitVertices(actual.Controls.AsSpan(), actual.Faces.AsSpan(),
                    out station))
                throw new InvalidOperationException("No limit vertices.");

            // Each lifted face point has limit response 4/9 and sends 1/9
            // to each axial neighbour. The selected faces share a side.
            var mean = 6.0000005;
            var want = surface ? mean * (4d / 9 + 5d / 36) / 2 : mean / 2;
            await Assert.That(station[left].Z).IsEqualTo(want).Within(1e-9);
            await Assert.That(station[right].Z).IsEqualTo(want).Within(1e-9);
            await Assert.That(edited[0].Details.IsDefaultOrEmpty).IsTrue();
            await Assert.That(edited[1].Details.Length).IsEqualTo(2);
        }
    }

    [Test]
    public async Task Should_constrain_after_removing_held_targets_and_keep_the_frozen_pairs_at_evaluator_stations()
    {
        var panel = Panel();
        var (splits, map, left, right) = SplitPair(panel);
        var centre = At(panel.Controls, 0, 0);
        FormCageLevel[] start = [new([new(centre, new(0, 0, 3.2))]), default];
        var before = Replay(panel, start);
        await Assert.That(panel.TryFitRefinedSmoothSelection(splits, start, [centre, left], 1, false,
            Plane, map, out var edited, strength: 1, frozen: [left, right])).IsTrue();
        var after = Replay(panel, edited.AsSpan());
        await Assert.That(after.Controls[left].Z).IsEqualTo(before.Controls[left].Z).Within(1e-10);
        await Assert.That(after.Controls[right].Z).IsEqualTo(before.Controls[right].Z).Within(1e-10);
        await Assert.That(after.Controls[centre].Z).IsEqualTo(.3).Within(1e-10);
        await Assert.That(edited[1].Details.Length).IsEqualTo(2);
        await Assert.That(panel.TryFitRefinedSmoothSelection(splits, start, [centre], 1, false,
            Plane, map, out var partial, frozen: [left])).IsFalse();
        await Assert.That(partial.IsEmpty).IsTrue();
        await Assert.That(panel.TryFitRefinedSmoothSelection(splits, start, [left], 1, false,
            Plane, map, out _, frozen: [left, right])).IsFalse();
    }

    [Test]
    public async Task Should_reject_hidden_copies_asymmetric_charts_and_lost_reflections_without_releasing_any_rows()
    {
        var panel = Panel();
        var (splits, map, left, right) = SplitPair(panel);
        FormCageLevel[] source = [default, new([new(left, new(0, 0, 6)), new(right, new(0, 0, 6))])];
        var centre = At(panel.Controls, 0, 0);
        await Assert.That(panel.TryFitRefinedSmoothSelection([splits[0]], source, [left], 0, false, Plane, map,
            out var asymmetric)).IsFalse();
        await Assert.That(asymmetric.IsEmpty).IsTrue();
        await Assert.That(panel.TryFitRefinedSmoothSelection(splits, source, [left], 0, false, Plane, map.AsSpan(0, 25),
            out _)).IsFalse();
        await Assert.That(panel.TryFitRefinedSmoothSelection(splits, source, [left], 0, false, default, map, out _)).IsFalse();
        await Assert.That(panel.TryFitRefinedSmoothSelection(splits, source, [left], 0, false,
            new(new(.25, 0, 0), new(1, 0, 0)), map, out var drift)).IsFalse();
        await Assert.That(drift.IsEmpty).IsTrue();
        await Assert.That(panel.TryFitRefinedSmoothSelection(splits, source, [left], 0, false, Plane, map,
            out _, creases: [new(new(centre, At(panel.Controls, -10, 0)), 2)])).IsFalse();
        var broken = map.ToArray();
        broken[left] = left;
        await Assert.That(panel.TryFitRefinedSmoothSelection(splits, source, [left], 0, false,
            Plane, broken, out _)).IsFalse();
        await Assert.That(() => panel.TryFitRefinedSmoothSelection(splits, source, [left], 0, false,
            Plane, map, out _, cancellationToken: new(true))).Throws<OperationCanceledException>();
        await Assert.That(source[1].Details[0].Offset.Z).IsEqualTo(6d);
    }

    private static FormControlCage3d Panel() =>
        FormControlCage3d.TryCreatePrimitive(FormCagePrimitive.Plane, new(new(40, 40, 1), (4, 4, 1)), out var sheet)
            ? sheet : throw new InvalidOperationException("Missing sheet.");

    private static int Root(FormControlCage3d panel, int x, int y)
    {
        for (var i = 0; i < panel.Faces.Length; i++)
        {
            var p = panel.Controls[panel.Faces[i].A];
            if (p.X == x && p.Y == y)
                return i;
        }
        throw new InvalidOperationException("No base slot.");
    }

    private static (FormFaceRefinement[] Splits, int[] Map, int Left, int Right) SplitPair(FormControlCage3d panel)
    {
        FormFaceRefinement[] plan = [new(Root(panel, -10, -10), 2, 2), new(Root(panel, 0, -10), 2, 2)];
        var cage = Replay(panel, [default, default]);
        var stations = cage.Controls.AsSpan();
        return (plan, Pairs(stations), At(stations, -5, -5), At(stations, 5, -5));
    }

    private static int At(ReadOnlySpan<Point3d> stations, double x, double y)
    {
        for (var i = 0; i < stations.Length; i++)
            if (stations[i].X == x && stations[i].Y == y)
                return i;
        throw new InvalidOperationException("No matching control.");
    }

    private static int[] Pairs(ReadOnlySpan<Point3d> controls)
    {
        var partners = new int[controls.Length];
        for (var i = 0; i < controls.Length; i++)
            partners[i] = At(controls, -controls[i].X, controls[i].Y);
        return partners;
    }

    private static CatmullClarkRefinement Replay(FormControlCage3d panel, ReadOnlySpan<FormCageLevel> levels) =>
        panel.TryReplayLevels(levels.Length - 1, levels, out var net)
            ? net : throw new InvalidOperationException("Missing evaluator.");
}
