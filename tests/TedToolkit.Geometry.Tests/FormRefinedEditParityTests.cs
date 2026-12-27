// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays feature-forms/src/smooth.rs and engine/src/cmd/forms_prototype.rs::tests
// (smooth_of_a_refined_form_uses_each_level, smooth_moves_the_mirror_side_alike_and_scales_by_weight,
// smooth_with_its_defaults_moves_control_points_at_the_default_display_level).

using System.Collections.Immutable;

namespace TedToolkit.Geometry.Tests;

internal sealed class FormRefinedEditParityTests
{
    [Test]
    public async Task Should_lower_the_refined_middle_and_ignore_a_fine_side_when_editing_the_coarse_centre()
    {
        var (panel, plan, middle, side, centre) = RefinedPanel();
        foreach (var id in new[] { middle, side })
        {
            FormCageLevel[] start = [default, new([new(id, new(0, 0, 4))])];
            await Assert.That(panel.TrySmoothRefinedSelection(plan, start, [id], 3, false, out var edited,
                strength: 1)).IsTrue();
            var after = Evaluate(panel, edited);
            await Assert.That(after.Controls[id].Z).IsEqualTo(0d).Within(1e-11);
            await Assert.That(edited[0].Details.IsDefaultOrEmpty).IsTrue();
            await Assert.That(start[1].Details[0].Offset.Z).IsEqualTo(4d);
        }

        FormCageLevel[] lifted = [default, new([new(side, new(0, 0, 4))])];
        await Assert.That(panel.TrySmoothRefinedSelection(plan, lifted, [centre], 0, false, out var none,
            strength: 1)).IsFalse();
        await Assert.That(none.IsEmpty).IsTrue();

        // The other 22 controls of smooth.rs include the four T junctions.
        // Each sees all four evaluator neighbours instead of three on the skin.
        var flat = Layout(panel, plan);
        var inside = Enumerable.Range(0, flat.ControlLevels.Length)
            .Where(i => flat.ControlLevels[i] >= 0 && Math.Abs(flat.Evaluator.Controls[i].X) < 19 &&
                Math.Abs(flat.Evaluator.Controls[i].Y) < 19).ToArray();
        foreach (var mode in new[] { FormCageSmoothing.Smooth, FormCageSmoothing.EvenOut })
            await Assert.That(panel.TrySmoothRefinedSelection(plan, [], inside, 0, false, out _,
                mode: mode, strength: 1, iterations: 3)).IsFalse();
    }

    [Test]
    public async Task Should_use_the_regular_limit_stencil_for_the_step_and_for_the_detail_response()
    {
        var (panel, plan, middle, _, _) = RefinedPanel();
        FormCageLevel[] lifted = [default, new([new(middle, new(0, 0, 9))])];
        // On the regular interior a unit detail contributes 4/9 to its own
        // limit, 1/9 to each axial neighbour. The target is 1, requiring 9/4.
        await Assert.That(panel.TrySmoothRefinedSelection(plan, lifted, [middle], 1, true, out var edited,
            strength: 1)).IsTrue();
        await Assert.That(edited[1].Details.Single().Offset.Z).IsEqualTo(2.25).Within(1e-10);
        var result = Evaluate(panel, edited);
        if (!CatmullClarkSubdivision3d.TryEvaluateLimitVertices(result.Controls.AsSpan(), result.Faces.AsSpan(), out var limits))
            throw new InvalidOperationException("Missing limit net.");
        await Assert.That(limits[middle].Z).IsEqualTo(1d).Within(1e-10);
        await Assert.That(panel.TrySmoothRefinedSelection(plan, lifted, [middle], 1, false, out var cage,
            strength: 1)).IsTrue();
        await Assert.That(Evaluate(panel, cage).Controls[middle].Z).IsEqualTo(0d).Within(1e-10);
    }

    [Test]
    public async Task Should_step_both_depths_together_then_solve_the_triangular_response_in_birth_order()
    {
        var (panel, plan, _, side, centre) = RefinedPanel();
        FormCageLevel[] start = [new([new(centre, new(0, 0, 3.2))]), default];
        // One refinement of 3.2 gives the centre 1.8, its old neighbours
        // .3, the edge point 1.2 and both incident face points .8.
        // The side sees (.3 + 1.8 + .8 + .8) / 4 before the centre moves.
        foreach (var (passes, sideTarget) in new[] { (1, .925), (2, .55) })
        {
            await Assert.That(panel.TrySmoothRefinedSelection(plan, start, [side, centre], 0, false, out var edited,
                strength: 1, iterations: passes)).IsTrue();
            var result = Evaluate(panel, edited);
            await Assert.That(result.Controls[centre].Z).IsEqualTo(.3).Within(1e-11);
            await Assert.That(result.Controls[side].Z).IsEqualTo(sideTarget).Within(1e-11);
            // The remaining coarse displacement is .3 / (9/16), of which
            // 3/8 reaches the side. Only its residual is a new fine detail.
            await Assert.That(edited[0].Details.Single().Offset.Z).IsEqualTo(8d / 15).Within(1e-11);
            await Assert.That(edited[1].Details.Single().Offset.Z).IsEqualTo(sideTarget - .2).Within(1e-11);
        }

        await Assert.That(panel.TrySmoothRefinedSelection(plan, start, [centre], 0, false, out var held,
            strength: 1, frozen: [side])).IsTrue();
        await Assert.That(Evaluate(panel, held).Controls[side].Z).IsEqualTo(1.2).Within(1e-11);
        await Assert.That(held[1].Details.Single().Offset.Z).IsEqualTo(1d).Within(1e-11);
    }

    [Test]
    public async Task Should_find_only_eight_moving_rim_points_from_an_empty_selection_on_the_locally_flat_sheet()
    {
        var (panel, plan, _, _, _) = RefinedPanel();
        var initial = Layout(panel, plan);
        await Assert.That(initial.ControlLevels.Count(depth => depth >= 0)).IsEqualTo(30);
        await Assert.That(initial.ControlLevels.Count(depth => depth == -1)).IsEqualTo(51);
        var rim = At(initial.Evaluator.Controls.AsSpan(), -10, -20);
        foreach (var mode in new[] { FormCageSmoothing.Smooth, FormCageSmoothing.EvenOut })
        {
            await Assert.That(panel.TrySmoothRefinedSelection(plan, [], [], 0, false, out var edited,
                mode: mode, strength: 1)).IsTrue();
            var before = initial.Evaluator.Controls;
            var after = Evaluate(panel, edited);
            await Assert.That(edited[0].Details.Length).IsEqualTo(8);
            await Assert.That(edited[1].Details.IsDefaultOrEmpty).IsTrue();
            // The displayed rim corner is 1.25 in from each side. Its
            // neighbour slides half the difference of distances along the rim.
            await Assert.That(before[rim].X).IsEqualTo(-10d);
            await Assert.That(after.Controls[rim].X).IsEqualTo(-10 + (10 - Math.Sqrt(78.125)) / 2).Within(1e-9);
        }
    }

    [Test]
    public async Task Should_share_the_larger_weight_before_filtering_the_boundary_and_merge_simultaneous_steps()
    {
        var (panel, plan, middle, _, _) = RefinedPanel();
        // Two adjacent root faces give two visible, level-one centres.
        var adjacent = RootAt(panel, 0, -10);
        FormFaceRefinement[] both = [.. plan, new(adjacent, 2, 2)];
        var layout = Layout(panel, both);
        var other = At(layout.Evaluator.Controls.AsSpan(), 5, -5);
        var pair = Enumerable.Range(0, layout.ControlLevels.Length).ToArray();
        (pair[middle], pair[other]) = (other, middle);
        FormCageLevel[] start = [default, new([new(middle, new(0, 0, 6)), new(other, new(0, 0, 6))])];
        foreach (var weights in new[] { ImmutableArray.Create(.5, 1d), ImmutableArray.Create(1d, .5) })
        {
            await Assert.That(panel.TrySmoothRefinedSelection(both, start, [middle, other], 0, false,
                out var merged, weights, strength: 1, mirrorPartners: pair)).IsTrue();
            var result = Evaluate(panel, merged);
            await Assert.That(result.Controls[middle].Z).IsEqualTo(0d).Within(1e-10);
            await Assert.That(result.Controls[other].Z).IsEqualTo(0d).Within(1e-10);
        }
        await Assert.That(panel.TrySmoothRefinedSelection(both, start, [middle], 0, false, out var shared, [.5],
            strength: 1, mirrorPartners: pair, fixedBoundary: [middle])).IsTrue();
        var rightOnly = Evaluate(panel, shared);
        await Assert.That(rightOnly.Controls[middle].Z).IsEqualTo(6d);
        await Assert.That(rightOnly.Controls[other].Z).IsEqualTo(3d);
    }

    [Test]
    public async Task Should_ignore_hidden_controls_as_picks_and_refuse_bad_rows_without_publishing_an_edit()
    {
        var (panel, plan, middle, side, centre) = RefinedPanel();
        var net = Layout(panel, plan);
        var hidden = net.ControlLevels.IndexOf(-1);
        FormCageLevel[] start = [default, new([new(side, new(0, 0, 4))])];
        foreach (var invalid in new[] { double.NaN, double.NegativeInfinity, -.1, 1.1 })
            await Assert.That(panel.TrySmoothRefinedSelection(plan, start, [side], 0, false, out _, [invalid])).IsFalse();
        await Assert.That(panel.TrySmoothRefinedSelection(plan, start, [side, side], 0, false, out _, [0, 1])).IsFalse();
        await Assert.That(panel.TrySmoothRefinedSelection(plan, start, [side], 0, false, out _, [])).IsFalse();
        await Assert.That(panel.TrySmoothRefinedSelection(plan, start, [side, hidden], 0, false, out _)).IsFalse();
        await Assert.That(panel.TrySmoothRefinedSelection(plan, start, [side], 0, false, out _, mirrorPartners: [1, 1])).IsFalse();
        await Assert.That(panel.TrySmoothRefinedSelection(plan, start, [side], 0, false, out _, fixedBoundary: [side])).IsFalse();
        await Assert.That(panel.TrySmoothRefinedSelection(plan, start, [side], 0, false, out _, frozen: [side])).IsFalse();
        await Assert.That(panel.TrySmoothRefinedSelection(plan, start, [side], 5, false, out _)).IsFalse();
        await Assert.That(panel.TrySmoothRefinedSelection(plan, start, [side], 0, false, out var empty, strength: 0)).IsFalse();
        await Assert.That(empty.IsEmpty).IsTrue();
        await Assert.That(panel.TrySmoothRefinedSelection(plan, start, [middle], 0, false, out _, deletedFaces: [16])).IsFalse();
        await Assert.That(panel.TrySmoothRefinedSelection(plan, [new([new(centre, new(0, 0, 1))])], [centre],
            0, false, out _)).IsFalse();
        await Assert.That(() => panel.TrySmoothRefinedSelection(plan, start, [side], 0, false, out _,
            cancellationToken: new(true))).Throws<OperationCanceledException>();
        await Assert.That(start[1].Details[0].Offset.Z).IsEqualTo(4d);
    }

    private static (FormControlCage3d Cage, FormFaceRefinement[] Plan, int Middle, int Side, int Centre) RefinedPanel()
    {
        if (!FormControlCage3d.TryCreatePrimitive(FormCagePrimitive.Plane, new(new(40, 40, 1), (4, 4, 1)), out var panel))
            throw new InvalidOperationException("Missing plane.");
        FormFaceRefinement[] plan = [new(RootAt(panel, -10, -10), 2, 2)];
        var points = Layout(panel, plan).Evaluator.Controls;
        return (panel, plan, At(points.AsSpan(), -5, -5), At(points.AsSpan(), -5, 0), At(points.AsSpan(), 0, 0));
    }

    private static FormLevelLayout Layout(FormControlCage3d root, FormFaceRefinement[] plan) =>
        root.TryBuildLevelLayout(plan, out var layout)
            ? layout : throw new InvalidOperationException("Missing layout.");

    private static CatmullClarkRefinement Evaluate(FormControlCage3d root, ImmutableArray<FormCageLevel> edited) =>
        root.TryReplayLevels(edited.Length - 1, edited.AsSpan(), out var result)
            ? result : throw new InvalidOperationException("Invalid replacement levels.");

    private static int At(ReadOnlySpan<Point3d> points, double x, double y)
    {
        for (var i = 0; i < points.Length; i++)
            if (points[i].X == x && points[i].Y == y)
                return i;
        throw new InvalidOperationException("Missing station.");
    }

    private static int RootAt(FormControlCage3d panel, double x, double y)
    {
        for (var i = 0; i < panel.Faces.Length; i++)
        {
            var p = panel.Controls[panel.Faces[i].A];
            if (p.X == x && p.Y == y)
                return i;
        }
        throw new InvalidOperationException("Missing face.");
    }
}
