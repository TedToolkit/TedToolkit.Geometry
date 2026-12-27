// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays engine/src/cmd/forms_prototype.rs::smooth_leaves_the_rim_of_a_trim_wall_to_the_form
// and feature-forms/src/hierarchy/trim_wall.rs::append_preview.

namespace TedToolkit.Geometry.Tests;

internal sealed class FormTrimWallSmoothParityTests
{
    private static readonly Vector3d Up = new(0, 0, 2);

    [Test]
    public async Task Should_replay_all_picks_on_the_perforated_panel_then_hold_the_translated_rim_on_its_own()
    {
        var panel = Panel();
        var raised = At(panel.Controls, 5, 5);
        var a = At(panel.Controls, 0, 5);
        var b = At(panel.Controls, 10, 5);
        var c = At(panel.Controls, 5, 0);
        var d = At(panel.Controls, 5, 10);
        FormRefinedHistory input = new([new(5, 2, 2)], [new([new(raised, new(0, 0, 4))]), default], [16]);
        if (!panel.TryBuildLevelLayout(input.Splits.AsSpan(), out var layout, input.DeletedFaces.AsSpan(), input.Levels.AsSpan()))
            throw new InvalidOperationException("Expected a split sheet.");
        // Slot 16 retires the lower-left child. Its upper neighbour 18
        // keeps the directed bottom edge. The caller may pick either end first.
        var edge = layout.Charts[18].Corners ?? throw new InvalidOperationException("Expected the active upper child.");
        var foot = new CageEdge(edge.B, edge.A);
        if (!panel.TryReadTrimWall(input, foot, Up, 1, out var start))
            throw new InvalidOperationException("Expected the two-point rim.");
        await Assert.That(start.Owner).IsEqualTo(18);
        await Assert.That(start.Foot).IsEqualTo(new CageEdge(edge.A, edge.B));
        await Assert.That(start.Rim.Start).IsEqualTo(layout.Evaluator.Controls.Length);
        await Assert.That(start.Rim.End).IsEqualTo(start.Rim.Start + 1);
        var before = layout.Evaluator.Controls;
        var expected = (before[a].Z + before[b].Z + before[c].Z + before[d].Z) / 4;
        var rim = start.Rim;

        if (!panel.TrySmoothWithTrimWall(input, foot, Up, [], 1, false, out var edited, out var now, strength: 1) ||
            !panel.TryReplayLevels(1, edited.Levels.AsSpan(), out var replay))
            throw new InvalidOperationException("Failed to refit the panel.");
        await Assert.That(replay.Controls[raised].Z).IsEqualTo(expected).Within(1e-8);
        await Assert.That(replay.Controls[raised].Z).IsLessThan(2d);
        await Assert.That(now.Rim).IsEqualTo(rim);
        await Assert.That(now.Wall.StartControl).IsEqualTo(replay.Controls[edge.A].Along(Up, 1));
        await Assert.That(now.Wall.EndControl).IsEqualTo(replay.Controls[edge.B].Along(Up, 1));
        await Assert.That(now.Wall.Top[0]).IsEqualTo(now.Stations[0].Along(Up, 1));
        await Assert.That(now.Wall.Top[^1]).IsEqualTo(now.Stations[^1].Along(Up, 1));

        await Assert.That(panel.TrySmoothWithTrimWall(edited, foot, Up, [rim.Start, rim.End], 1, false,
            out var noEdit, out var noWall)).IsFalse();
        await Assert.That(noEdit).IsNull();
        await Assert.That(noWall).IsNull();
        await Assert.That(input.Levels[0].Details.Single().Offset.Z).IsEqualTo(4d);
    }

    [Test]
    public async Task Should_keep_one_detail_for_a_mixed_pick_and_refuse_open_or_ambiguous_attachments()
    {
        var panel = Panel();
        var lifted = At(panel.Controls, 5, 5);
        FormRefinedHistory input = new([new(5, 2, 2)], [new([new(lifted, new(0, 0, 4))]), default], [16]);
        if (!panel.TryBuildLevelLayout(input.Splits.AsSpan(), out var net, input.DeletedFaces.AsSpan(), input.Levels.AsSpan()) ||
            net.Charts[18].Corners is not { } leaf)
            throw new InvalidOperationException("Invalid panel.");
        var foot = new CageEdge(leaf.A, leaf.B);
        var rim = net.Evaluator.Controls.Length;
        if (!panel.TrySmoothWithTrimWall(input, foot, Up, [rim, lifted, rim + 1], 0, false,
                out var mixed, out _, [0, .25, 1]) ||
            !panel.TrySmoothRefinedSelection(input.Splits.AsSpan(), input.Levels.AsSpan(),
                [lifted], 0, false, out var reference, [.25], deletedFaces: [16]))
            throw new InvalidOperationException("Expected editable control.");
        await Assert.That(mixed.Levels[0].Details.SequenceEqual(reference[0].Details)).IsTrue();
        await Assert.That(mixed.Levels[1].Details.IsDefaultOrEmpty).IsTrue();
        // Only a sharpness row authored above the root changes eligibility.
        var baseCorner = input with { Levels = [new(Sharpness: new(Corners: [new(lifted, 2)])), default] };
        await Assert.That(panel.TryReadTrimWall(baseCorner, foot, Up, 0, out _)).IsTrue();
        var localCorner = input with { Levels = [default, new(Sharpness: new(Corners: [new(lifted, 2)]))] };
        await Assert.That(panel.TryReadTrimWall(localCorner, foot, Up, 0, out _)).IsFalse();
        var outer = new CageEdge(panel.Faces[0].A, panel.Faces[0].B);
        await Assert.That(panel.TryReadTrimWall(input, outer, Up, 0, out _)).IsFalse();
        await Assert.That(panel.TryReadTrimWall(input, new(leaf.C, leaf.D), Up, 0, out _)).IsFalse();
        await Assert.That(panel.TryReadTrimWall(input, foot, default, 0, out _)).IsFalse();
        await Assert.That(panel.TrySmoothWithTrimWall(input, foot, Up, [rim, lifted, rim], 0, false, out _, out _)).IsFalse();
        await Assert.That(panel.TrySmoothWithTrimWall(input, foot, Up, [rim, lifted], 0, false, out _, out _,
            [double.NaN, 1])).IsFalse();
        await Assert.That(panel.TrySmoothWithTrimWall(input, foot, Up, [rim + 2, lifted], 0, false, out _, out _)).IsFalse();
        await Assert.That(() => panel.TryReadTrimWall(input, foot, Up, 0, out _, new(true))).Throws<OperationCanceledException>();
    }

    private static FormControlCage3d Panel() =>
        FormControlCage3d.TryCreatePrimitive(FormCagePrimitive.Plane, new(new(20, 20, 1), (4, 4, 1)), out var panel)
            ? panel : throw new InvalidOperationException("Expected a four-span plane.");

    private static int At(ReadOnlySpan<Point3d> controls, double x, double y)
    {
        for (var id = 0; id < controls.Length; id++)
            if (controls[id].X == x && controls[id].Y == y)
                return id;
        throw new InvalidOperationException("Expected an authored level-zero control.");
    }
}
