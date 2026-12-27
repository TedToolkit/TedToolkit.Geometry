// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays grouped splits from forms_prototype/symmetry.rs::refine_symmetric and
// a second asymmetric choice with the partner relation of the new evaluator.

namespace TedToolkit.Geometry.Tests;

internal sealed class FormCircularReplayParityTests
{
    [Test]
    public async Task Should_apply_a_second_quarter_turn_round_to_the_new_charts_and_preserve_authored_rows()
    {
        var (panel, turn) = Grid(2);
        var centre = panel.Faces[0].C;
        FormRefinedHistory original = new(Levels: [new([new(centre, new(0, 0, 4))])]);
        if (!panel.TryRefineCircularFaces(original, turn, [0], 2, 1, out var first, [centre]))
            throw new InvalidOperationException("First round failed.");
        await Assert.That(first.History.Splits.Length).IsEqualTo(4);
        await Assert.That(first.Layout.Charts.Length).IsEqualTo(12);
        await Assert.That(first.Layout.Evaluator.Controls.Length).IsEqualTo(25);
        await Assert.That(first.Frozen.SequenceEqual([centre])).IsTrue();
        await Assert.That(first.History.Levels.Length).IsEqualTo(2);
        if (!panel.TryRefineCircularFaces(first.History, first.Symmetry, [9], 4, 1, out var next, first.Frozen.AsSpan()))
            throw new InvalidOperationException("Second round failed.");
        FormFaceRefinement[] tail = [new(5, 1, 4), new(6, 1, 4), new(9, 4, 1), new(10, 4, 1)];
        await Assert.That(next.History.Splits.Skip(4).SequenceEqual(tail)).IsTrue();
        await Assert.That(next.History.Levels.Length).IsEqualTo(4);
        await Assert.That(next.History.Levels[0]).IsEqualTo(original.Levels[0]);
        await Assert.That(next.Layout.Charts.Length).IsEqualTo(28);
        await Assert.That(next.Layout.Charts[9].Boundary.IsDefaultOrEmpty).IsTrue();
        await Assert.That(next.Layout.Evaluator.Controls.Length).IsEqualTo(289);
        await Assert.That(next.Symmetry.Partners.Length).IsEqualTo(289);
        await Assert.That(next.Frozen.SequenceEqual([centre])).IsTrue();
        await Assert.That(next.Symmetry.TryExpandLogicalFaceSelection(next.Layout.Charts.AsSpan(),
            next.Layout.ControlLevels.AsSpan(), [12], out var copies)).IsTrue();
        await Assert.That(copies.Length).IsEqualTo(4);
        await Assert.That(first.Layout.Charts[9].Boundary.IsDefaultOrEmpty).IsFalse();
    }

    [Test]
    public async Task Should_merge_a_self_orbit_and_decline_stale_bindings_and_incomplete_holds()
    {
        var (panel, turn) = Grid(1);
        var history = new FormRefinedHistory();
        if (!panel.TryRefineCircularFaces(history, turn, [0], 4, 1, out var split, [0, 1, 2, 3]))
            throw new InvalidOperationException("The selected chart is its own image.");
        await Assert.That(split.History.Splits.Single()).IsEqualTo(new FormFaceRefinement(0, 4, 4));
        await Assert.That(split.Layout.Charts.Length).IsEqualTo(17);
        await Assert.That(split.Frozen.SequenceEqual([0, 1, 2, 3])).IsTrue();
        await Assert.That(panel.TryRefineCircularFaces(split.History, turn, [1], 2, 1, out var stale)).IsFalse();
        await Assert.That(stale).IsNull();
        await Assert.That(panel.TryRefineCircularFaces(split.History, split.Symmetry, [0], 2, 1, out _)).IsFalse();
        await Assert.That(panel.TryRefineCircularFaces(history, turn, [0], 2, 1, out _, [0])).IsFalse();
        await Assert.That(panel.TryRefineCircularFaces(history, turn, [0, 0], 2, 1, out _)).IsFalse();
        await Assert.That(history.Splits.IsDefault).IsTrue();
    }

    private static (FormControlCage3d Cage, FormCircularSymmetry3d Turn) Grid(int spans)
    {
        if (!FormControlCage3d.TryCreatePrimitive(FormCagePrimitive.Plane, new(new(40, 40, 1), (spans, spans, 1)), out var panel) ||
            !FormCircularSymmetry3d.TryDerive(panel, default, new(0, 0, 1), 4, out var turn))
            throw new InvalidOperationException("Expected a square quarter-turn cage.");
        return (panel, turn);
    }
}
