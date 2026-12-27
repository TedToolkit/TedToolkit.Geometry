// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays hierarchical_crease_mirrors_evaluator_segments_and_active_points
// and the sparse terminal sharpness rules in feature-forms/src/hierarchy.rs.

namespace TedToolkit.Geometry.Tests;

internal sealed class FormRefinedCreaseParityTests
{
    [Test]
    public async Task Should_follow_both_mirrored_paths_and_clear_only_their_final_constraints()
    {
        if (!FormControlCage3d.TryCreatePrimitive(FormCagePrimitive.Plane, new(new(30, 20, 1), (3, 1, 1)), out var panel))
            throw new InvalidOperationException("Missing panel.");
        FormFaceRefinement[] splits = [new(0, 2, 1), new(2, 2, 1)];
        FormCageLevel[] levels = [default, default];
        if (!panel.TryBuildLevelLayout(splits, out var net))
            throw new InvalidOperationException("Missing logical seam.");
        var controls = net.Evaluator.Controls;
        var partners = controls.Select(p => Enumerable.Range(0, controls.Length)
            .Single(id => Math.Abs(controls[id].X + p.X) < 1e-9 &&
                          Math.Abs(controls[id].Y - p.Y) < 1e-9 && Math.Abs(controls[id].Z - p.Z) < 1e-9)).ToArray();
        var seam = net.Paths.Single(pair => pair.Value.All(i => Math.Abs(controls[i].X + 10) < 1e-10));
        var (a, b) = seam.Key;
        await Assert.That(seam.Value.Length).IsEqualTo(3);
        await Assert.That(panel.TrySetRefinedCreases(splits, levels, [new(b, a)], [a], 2.5, out var edited, partners)).IsTrue();
        if (!panel.TryReplayLevels(1, edited.AsSpan(), out var after))
            throw new InvalidOperationException("Could not replay creases.");
        await Assert.That(after.Creases.Length).IsEqualTo(4);
        await Assert.That(after.Creases.All(c => c.Sharpness == 2.5)).IsTrue();
        await Assert.That(after.CornerSharpness.Count(s => s == 2.5)).IsEqualTo(2);
        await Assert.That(after.CornerSharpness[partners[a]]).IsEqualTo(2.5);
        await Assert.That(panel.TrySetRefinedCreases(splits, edited.AsSpan(), [new(a, b)], [a], 0, out var undone, partners)).IsTrue();
        await Assert.That(undone.SequenceEqual(levels)).IsTrue();
    }

    [Test]
    public async Task Should_decay_a_parent_but_override_a_local_path_and_remove_an_inherited_segment()
    {
        var panel = Square();
        FormFaceRefinement[] splits = [new(0, 2, 1)];
        FormCageLevel[] levels = [default, default];
        // Control 4 bisects the base pair (0,1). The full edge lives at
        // depth zero, while the half-edge receives its own terminal value.
        await Assert.That(panel.TrySetRefinedCreases(splits, levels, [new(1, 0), new(0, 4)], [0, 4], 3, out var edited)).IsTrue();
        if (!panel.TryReplayLevels(1, edited.AsSpan(), out var after))
            throw new InvalidOperationException("Expected a valid sharp cage.");
        await Assert.That(after.Creases.SequenceEqual([new SubdivisionCrease(new(0, 4), 3), new SubdivisionCrease(new(1, 4), 2)])).IsTrue();
        await Assert.That(after.CornerSharpness[0]).IsEqualTo(2);
        await Assert.That(after.CornerSharpness[4]).IsEqualTo(3);
        await Assert.That(panel.TrySetRefinedCreases(splits, edited.AsSpan(), [new(4, 0)], [4], 0, out var cleared)).IsTrue();
        await Assert.That(cleared[1].Sharpness!.Creases.Single().Sharpness).IsEqualTo(0);
        await Assert.That(cleared[1].Sharpness!.Corners.Length).IsEqualTo(0);
        await Assert.That(panel.TrySetRefinedCreases(splits, cleared.AsSpan(), [new(0, 4)], [], 2, out var restored)).IsTrue();
        await Assert.That(restored[1].Sharpness).IsNull();
        await Assert.That(panel.TrySetRefinedCreases(splits, restored.AsSpan(), [new(0, 1)], [0], 0, out var undo)).IsTrue();
        await Assert.That(undo.SequenceEqual(levels)).IsTrue();
    }

    [Test]
    public async Task Should_reject_hidden_points_and_broken_correspondences_before_exposing_a_coarse_edit()
    {
        var panel = Square();
        FormFaceRefinement[] splits = [new(0, 2, 1)];
        FormCageLevel[] levels = [default, default];
        await Assert.That(panel.TrySetRefinedCreases(splits, levels, [new(0, 1)], [8], 2, out var failed)).IsFalse();
        await Assert.That(failed.IsEmpty).IsTrue();
        await Assert.That(panel.TrySetRefinedCreases(splits, levels, [new(4, 5)], [], 0, out _)).IsFalse();
        await Assert.That(panel.TrySetRefinedCreases(splits, levels, [], [0], 1, out _, [0, 1])).IsFalse();
        await Assert.That(panel.TrySetRefinedCreases(splits, levels, [], [1], double.NaN, out _)).IsFalse();
        await Assert.That(levels.All(level => level.Sharpness is null)).IsTrue();
    }

    private static FormControlCage3d Square() =>
        new([new(0, 0, 0), new(1, 0, 0), new(1, 1, 0), new(0, 1, 0)], [new(0, 1, 2, 3)]);
}
