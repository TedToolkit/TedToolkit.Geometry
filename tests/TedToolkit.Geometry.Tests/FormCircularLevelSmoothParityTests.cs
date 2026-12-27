// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Exercises the four-sector route in cmd/forms_prototype.rs::smooth and
// forms_prototype.rs::set_hierarchical over the sheet of feature-forms/src/smooth.rs::tests.

using System.Collections.Immutable;

namespace TedToolkit.Geometry.Tests;

internal sealed class FormCircularLevelSmoothParityTests
{
    [Test]
    public async Task Should_share_once_before_each_depth_takes_its_step_then_fit_all_four_images()
    {
        var (baseNet, history, turn, pole, near) = RaisedSheet(6, 4);
        var orbit = turn.GetOrbit(near);
        var initial = Read(baseNet, history);
        await Assert.That(initial.ControlLevels[pole]).IsEqualTo(0);
        await Assert.That(initial.ControlLevels[near]).IsEqualTo(1);

        // Two fine stations step toward four neighbours while the held
        // pole also steps on its own coarser net. Its 4 mm detail falls to
        // zero in the stencil, so the next fine step sees that change.
        await Assert.That(turn.TryFitLevelSmoothSelection(baseNet, history, [near, pole], 0, false, out var single,
            strength: 1, frozen: [pole])).IsTrue();
        var first = Evaluate(baseNet, single);
        foreach (var id in orbit)
            await Near(first.Controls[id].Z, 1);
        await Assert.That(turn.TryFitLevelSmoothSelection(baseNet, history, [near, pole], 0, false, out var changed,
            strength: 1, iterations: 2, frozen: [pole])).IsTrue();
        var after = Evaluate(baseNet, changed);
        foreach (var id in orbit)
            await Near(after.Controls[id].Z, 0);
        await Near(after.Controls[pole].Z, 4);
        await Assert.That(changed[0].Details.IsDefaultOrEmpty).IsTrue();
        await Assert.That(changed[1].Details.Length).IsEqualTo(5);

        // The pole uses ten-millimetre neighbours at its own depth. With
        // no detail at the pole, raised fine neighbours give it no vote.
        var (_, ringOnly, _, _, _) = RaisedSheet(6, 0);
        await Assert.That(turn.TryFitLevelSmoothSelection(baseNet, ringOnly, [pole], 0, false, out _, strength: 1)).IsFalse();
        await Assert.That(ringOnly.Levels[1].Details.All(row => row.Offset.Z == 6)).IsTrue();
    }

    [Test]
    public async Task Should_use_the_authored_snapshot_and_a_live_partner_maximum_for_neighbouring_picks()
    {
        var (panel, history, turn, _, near) = RaisedSheet(6, 0);
        var first = turn.GetOrbit(near).Min();
        var second = turn.Partners[first];
        // First→second shares 1. The original second→third shares .25.
        // The three moving copies arrive at 0, 4.5 and 4.5 in a single step.
        await Assert.That(turn.TryFitLevelSmoothSelection(panel, history, [second, first], 0, false,
            out var mixed, [.25, 1], strength: 1)).IsTrue();
        await Assert.That(turn.TryFitLevelSmoothSelection(panel, history, [first, second], 0, false,
            out var sorted, [1, .25], strength: 1)).IsTrue();
        await Assert.That(mixed[1].Details.SequenceEqual(sorted[1].Details)).IsTrue();
        foreach (var id in turn.GetOrbit(first))
            await Near(Evaluate(panel, mixed).Controls[id].Z, 3);

        // Empty picks walk only visible cycles. The entire ring is
        // selected here while the unmoved axis stays exactly on the axis.
        await Assert.That(turn.TryFitLevelSmoothSelection(panel, history, [], 0, false,
            out var all, strength: 1)).IsTrue();
        var complete = Evaluate(panel, all);
        foreach (var id in turn.GetOrbit(first))
            await Near(complete.Controls[id].Z, 0);
    }

    [Test]
    public async Task Should_fit_all_four_limit_positions_but_hold_the_selected_axis_station_in_control_space()
    {
        var (panel, history, turn, pole, near) = RaisedSheet(0, 9);
        // A 9 mm detail at the centre gives a regular limit of 4 there,
        // 1 at its axial neighbours and .25 at its diagonal neighbours.
        // Each picked neighbour therefore wants (4 + .25 + .25 + 0) / 4.
        await Assert.That(turn.TryFitLevelSmoothSelection(panel, history, [pole, near], 1, true, out var edits,
            strength: 1, frozen: [pole])).IsTrue();
        var candidate = Evaluate(panel, edits);
        await Near(candidate.Controls[pole].Z, 9);
        if (!CatmullClarkSubdivision3d.TryEvaluateLimitVertices(candidate.Controls.AsSpan(), candidate.Faces.AsSpan(),
                out var limits))
            throw new InvalidOperationException("Missing regular limit net.");
        foreach (var id in turn.GetOrbit(near))
        {
            // Each row sees its own 4/9 plus two 1/36 cross terms.
            await Near(candidate.Controls[id].Z, .25);
            await Near(limits[id].Z, 1.125);
        }
        await Near(limits[pole].Z, 4 + 1d / 9);
        await Assert.That(edits[0].Details.IsDefaultOrEmpty).IsTrue();

        // This axis control was born at depth zero. It cannot see the lifted
        // stations half a cell away when smoothing the control cage.
        await Assert.That(turn.TryFitLevelSmoothSelection(panel, history, [pole], 0, false, out var coarse,
            strength: 1)).IsTrue();
        var shown = Evaluate(panel, coarse);
        await Near(shown.Controls[pole].Z, 0);
        await Near(coarse[0].Details.Single().Offset.Z, -16);
        await Assert.That(coarse[1].Details.Single().Offset.Z).IsEqualTo(9d);
    }

    [Test]
    public async Task Should_keep_the_original_hierarchy_on_a_hidden_stale_or_partially_held_request()
    {
        var (panel, history, turn, pole, near) = RaisedSheet(6, 0);
        var layout = Read(panel, history);
        var hidden = layout.ControlLevels.IndexOf(-1);
        var orbit = turn.GetOrbit(near);
        await Assert.That(turn.TryFitLevelSmoothSelection(panel, history, [hidden], 0, false, out _)).IsFalse();
        await Assert.That(turn.TryFitLevelSmoothSelection(panel, history, [near], 0, false, out _,
            frozen: [near])).IsFalse();
        await Assert.That(turn.TryFitLevelSmoothSelection(panel, history, [near], 0, false, out _,
            frozen: orbit)).IsFalse();
        await Assert.That(turn.TryFitLevelSmoothSelection(panel, history, [near], 0, false, out _,
            frozen: [pole, pole])).IsFalse();
        await Assert.That(turn.TryFitLevelSmoothSelection(panel, history, [near, near], 0, false, out _)).IsFalse();
        await Assert.That(turn.TryFitLevelSmoothSelection(panel, history, [near], 0, false, out _, [double.NaN])).IsFalse();
        await Assert.That(turn.TryFitLevelSmoothSelection(panel, history, [near], 0, false, out _, [])).IsFalse();
        await Assert.That(turn.TryFitLevelSmoothSelection(panel, history, [near], 0, false, out _, [0])).IsFalse();
        await Assert.That(turn.TryFitLevelSmoothSelection(panel, history, [near], 5, false, out _)).IsFalse();
        await Assert.That(turn.TryFitLevelSmoothSelection(panel, history, [near], 0, false, out _, iterations: 101)).IsFalse();

        var partial = history with { Splits = [history.Splits[0]] };
        await Assert.That(turn.TryFitLevelSmoothSelection(panel, partial, [near], 0, false, out _)).IsFalse();
        var heldCorner = new FormCageLevel(Sharpness: new(Corners: [new(near, 1)]));
        var unequal = history with { Levels = [default, heldCorner] };
        await Assert.That(turn.TryFitLevelSmoothSelection(panel, unequal, [near], 0, false, out _)).IsFalse();
        var lost = history with { Levels = [default, new([new(near, new(0, 0, .001))])] };
        await Assert.That(turn.TryFitLevelSmoothSelection(panel, lost, [near], 0, false, out var refused)).IsFalse();
        await Assert.That(refused.IsEmpty).IsTrue();
        await Assert.That(() => turn.TryFitLevelSmoothSelection(panel, history, [near], 0, false, out _,
            cancellationToken: new(true))).Throws<OperationCanceledException>();
        await Assert.That(history.Levels[1].Details.Length).IsEqualTo(4);
    }

    [Test]
    public async Task Should_recreate_a_flat_history_only_at_the_visible_vertices_and_replay_the_crease_decay()
    {
        var (panel, history, turn, pole, _) = RaisedSheet(0, 0);
        var flat = history with { Levels = [] };
        await Assert.That(turn.TryFitLevelSmoothSelection(panel, flat, [], 0, false, out var boundary, strength: 1)).IsTrue();
        await Assert.That(boundary[0].Details.Length).IsEqualTo(8);
        await Assert.That(boundary[1].Details.IsDefaultOrEmpty).IsTrue();
        var bump = history with { Levels = [new([new(pole, new(0, 0, 3.2))]), default] };
        await Assert.That(turn.TryFitLevelSmoothSelection(panel, bump, [pole], 0, false, out var fit, strength: 1)).IsTrue();
        await Near(Evaluate(panel, fit).Controls[pole].Z, .3);
        // The inherited corner has already faded away at depth 1. The base
        // stencil must still pin it even with no selected fine controls.
        var pinned = bump with { Levels = [new(bump.Levels[0].Details, new(Corners: [new(pole, 1)])), default] };
        await Assert.That(turn.TryFitLevelSmoothSelection(panel, pinned, [pole], 0, false, out _)).IsFalse();
    }

    private static (FormControlCage3d Panel, FormRefinedHistory History, FormCircularSymmetry3d Turn, int Pole, int Near)
        RaisedSheet(double spokeHeight, double poleHeight)
    {
        if (!FormControlCage3d.TryCreatePrimitive(FormCagePrimitive.Plane, new(new(40, 40, 1), (4, 4, 1)), out var panel))
            throw new InvalidOperationException("Missing sheet.");
        FormFaceRefinement[] splits = [new(5, 2, 2), new(6, 2, 2), new(9, 2, 2), new(10, 2, 2)];
        if (!panel.TryBuildLevelLayout(splits, out var net) ||
            !FormCircularSymmetry3d.TryDerive(panel, default, new(0, 0, 1), 4, out var baseTurn) ||
            !baseTurn.TryRebindRefined(net, out var turn))
            throw new InvalidOperationException("Missing quarter turns.");
        var points = net.Evaluator.Controls.AsSpan();
        var pole = At(points, 0, 0);
        var near = At(points, -5, 0);
        var ring = turn.GetOrbit(near);
        var edits = ring.Where(_ => spokeHeight != 0).Select(id => new FormControlDisplacement(id, new(0, 0, spokeHeight))).ToList();
        if (poleHeight != 0)
            edits.Add(new(pole, new(0, 0, poleHeight)));
        FormRefinedHistory history = new([.. splits], [default, new([.. edits])]);
        return (panel, history, turn, pole, near);
    }

    private static int At(ReadOnlySpan<Point3d> points, double x, double y)
    {
        for (var i = 0; i < points.Length; i++)
            if (points[i].X == x && points[i].Y == y)
                return i;
        throw new InvalidOperationException("Missing level station.");
    }

    private static FormLevelLayout Read(FormControlCage3d panel, FormRefinedHistory source) =>
        panel.TryBuildLevelLayout(source.Splits.AsSpan(), out var net, levels: source.Levels.AsSpan())
            ? net : throw new InvalidOperationException("Missing layout.");

    private static CatmullClarkRefinement Evaluate(FormControlCage3d panel, ImmutableArray<FormCageLevel> levels) =>
        panel.TryReplayLevels(levels.Length - 1, levels.AsSpan(), out var result)
            ? result : throw new InvalidOperationException("Missing evaluator.");

    private static async Task Near(double actual, double expected) =>
        await Assert.That(actual).IsEqualTo(expected).Within(1e-10);
}
