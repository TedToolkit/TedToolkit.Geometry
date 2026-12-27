// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays engine/src/cmd/forms_prototype.rs::{smooth_moves_the_mirror_side_alike_and_scales_by_weight,
// smooth_keeps_the_rim_of_a_form_surface,smooth_of_surface_points_moves_the_surface_and_previews_like_any_tool,
// smooth_with_its_defaults_moves_control_points_at_the_default_display_level,a_refused_smooth_of_solved_points_says_how_many_would_move}.

namespace TedToolkit.Geometry.Tests;

internal sealed class FormSmoothFitParityTests
{
    private static readonly Plane3d AcrossX = new(default, new(1, 0, 0));

    [Test]
    public async Task Should_apply_the_greater_weight_to_both_sides_and_install_the_two_step_edit()
    {
        var grid = Sheet(4, [new(11, new(-10, 0, 6)), new(13, new(10, 0, 6))]);
        var partners = Mirror(5);
        await Assert.That(grid.TryFitSmoothSelection([11, 12], 3, false, out var both, strength: 1, iterations: 2,
            mirror: AcrossX, partners: partners)).IsTrue();
        await Check(both, new(11, new(-10, 0, .75)), new(13, new(10, 0, .75)));
        await Assert.That(grid.TryFitSmoothSelection([11], 3, false, out var half, [.5], strength: 1,
            mirror: AcrossX, partners: partners)).IsTrue();
        await Check(half, new(11, new(-10, 0, 3)), new(13, new(10, 0, 3)));
        await Assert.That(grid.TryFitSmoothSelection([13, 11], 3, false, out var full, [.5, 1], strength: 1,
            mirror: AcrossX, partners: partners)).IsTrue();
        await Check(full, new(11, new(-10, 0, 0)), new(13, new(10, 0, 0)));
        await Assert.That(grid.TryFitSmoothSelection([13, 11], 3, false, out var invalid, [-1, 1],
            mirror: AcrossX, partners: partners)).IsFalse();
        await Assert.That(invalid.Length).IsEqualTo(0);
    }

    [Test]
    public async Task Should_project_an_authored_seam_and_average_disagreeing_saved_copies_in_the_same_frame()
    {
        // symmetry.rs::validate_record admits a saved mirror by its reciprocal
        // partners. The two smoothed controls need not already agree.
        var grid = Sheet(4, [new(6, new(-10, -10, 8)), new(11, new(-10, 0, 6)),
            new(12, new(1, 0, 4)), new(13, new(10, 0, 6))]);
        Plane3d offset = new(new(.5, 0, 0), new(1, 0, 0));
        var partners = Mirror(5);
        // Raw stations are (-9.75,0,3), (0,0,3) and (10.25,0,1).
        // Reflect the first into the last's frame, then average 10.75 and 10.25.
        await Assert.That(grid.TryFitSmoothSelection([11, 12], 0, false, out var fitted,
            strength: 1, mirror: offset, partners: partners)).IsTrue();
        await Check(fitted, new(11, new(-9.5, 0, 2)), new(12, new(.5, 0, 3)), new(13, new(10.5, 0, 2)));

        await Assert.That(grid.TryFitSmoothSelection([11, 12], 1, true, out var solved, strength: 1,
            mirror: offset, partners: partners)).IsTrue();
        await Assert.That(solved.Select(move => move.Index).SequenceEqual([11, 12, 13])).IsTrue();
        await Assert.That(solved[1].Position.X).IsEqualTo(.5).Within(1e-12);
        await Assert.That(solved[0].Position.X + solved[2].Position.X).IsEqualTo(1d).Within(1e-12);
        await Assert.That(solved[0].Position.Z).IsEqualTo(solved[2].Position.Z).Within(1e-12);
        await Assert.That(grid.Controls[12]).IsEqualTo(new Point3d(1, 0, 4));
    }

    [Test]
    public async Task Should_hold_the_whole_guide_rim_and_use_the_same_stations_for_control_and_surface()
    {
        var grid = Sheet(2, [new(1, new(1, -10, 0)), new(4, new(1, 0, 1))]);
        foreach (var surface in new[] { false, true })
        {
            await Assert.That(grid.TryFitSmoothSelection([1], 3, surface, out var held, profile: (2, 2))).IsFalse();
            await Assert.That(held.Length).IsEqualTo(0);
            await Assert.That(grid.TryFitSmoothSelection([], 3, surface, out var result, strength: 1,
                profile: (2, 2))).IsTrue();
            await Check(result, new FormControlMove(4, new(.25, 0, 0)));
        }
        await Assert.That(grid.TryFitSmoothSelection([1], 3, false, out var slide, strength: 1)).IsTrue();
        await Check(slide, new FormControlMove(1, new(0, -10, 0)));
        await Assert.That(grid.TryFitSmoothSelection([], 3, true, out _, profile: (1, 3))).IsFalse();

        var faces = grid.Faces.ToArray();
        faces[0] = new(3, 4, 1, 0);
        var mixed = new FormControlCage3d(grid.Controls, faces);
        await Assert.That(mixed.TryFitSmoothSelection([4], 1, false, out _, profile: (2, 2))).IsFalse();
    }

    [Test]
    public async Task Should_drop_frozen_targets_only_after_smoothing_and_solve_only_the_remaining_limit_points()
    {
        var grid = Sheet(4, [new(12, new(0, 0, 6))]);
        await Assert.That(grid.TryFitSmoothSelection([11, 12], 3, false, out var one, iterations: 2, frozen: [12])).IsTrue();
        // After one half-step left = .75, centre = 3. The next half-step leaves
        // the left at .75 even though the frozen centre returns to its original 6.
        await Check(one, new FormControlMove(11, new(-10, 0, .75)));
        await Assert.That(grid.TryFitSmoothSelection([12], 1, true, out var held, frozen: [12])).IsFalse();
        await Assert.That(held.Length).IsEqualTo(0);
        await Assert.That(grid.TryFitSmoothSelection([12], 1, true, out var surface, strength: 1)).IsTrue();
        await Check(surface, new FormControlMove(12, new(0, 0, 1.5)));
        await Assert.That(grid.TryFitSmoothSelection([12], 3, false, out var sharp,
            cornerSharpness: Enumerable.Range(0, 25).Select(i => i == 12 ? 1d : 0d).ToArray())).IsFalse();
        await Assert.That(sharp.Length).IsEqualTo(0);
    }

    [Test]
    public async Task Should_preserve_the_unsolved_control_budget_and_publish_nothing_for_a_failed_fit()
    {
        var sheet = Sheet(8, [new(40, new(0, 0, 6))]);
        await Assert.That(sheet.TryFitSmoothSelection([], 3, false, out var moved)).IsTrue();
        await Assert.That(moved.Single(p => p.Index == 40).Position.Z).IsEqualTo(3d);
        await Assert.That(moved.Single(p => p.Index == 41).Position.Z).IsEqualTo(.75d);
        var flat = Sheet(16, []);
        var bowl = new FormControlCage3d(flat.Controls.ToArray().Select(p => p with
            { Z = (p.X * p.X + p.Y * p.Y) / 100 }).ToArray(), flat.Faces);
        await Assert.That(bowl.TryFitSmoothSelection([], 1, true, out var tooMany)).IsFalse();
        await Assert.That(tooMany.Length).IsEqualTo(0);
        await Assert.That(bowl.TryFitSmoothSelection([], 1, false, out var accepted)).IsTrue();
        await Assert.That(accepted.Length).IsGreaterThan(256);

        var partners = Mirror(9);
        await Assert.That(sheet.TryFitSmoothSelection([40], 1, false, out _, mirror: AcrossX)).IsFalse();
        await Assert.That(sheet.TryFitSmoothSelection([40], 1, false, out _, partners: partners)).IsFalse();
        await Assert.That(sheet.TryFitSmoothSelection([40], 1, false, out _, mirror: AcrossX, partners: partners,
            frozen: [39])).IsFalse();
        await Assert.That(sheet.TryFitSmoothSelection([40], 1, false, out var failed,
            mirror: new Plane3d(new(200_000, 0, 0), new(1, 0, 0)), partners: partners)).IsFalse();
        await Assert.That(failed.Length).IsEqualTo(0);
        await Assert.That(sheet.Controls[40].Z).IsEqualTo(6d);
    }

    private static int[] Mirror(int stride) =>
        Enumerable.Range(0, stride * stride).Select(i => i / stride * stride + stride - 1 - i % stride).ToArray();

    private static FormControlCage3d Sheet(int spans, FormControlMove[] edits)
    {
        var points = new Point3d[(spans + 1) * (spans + 1)];
        var faces = new List<CageQuad>();
        for (var y = 0; y <= spans; y++)
        for (var x = 0; x <= spans; x++)
        {
            var id = y * (spans + 1) + x;
            points[id] = new(10 * (x - spans / 2), 10 * (y - spans / 2), 0);
            if (x < spans && y < spans)
                faces.Add(new(id, id + 1, id + spans + 2, id + spans + 1));
        }
        foreach (var (id, point) in edits)
            points[id] = point;
        return new(points, faces.ToArray());
    }

    private static async Task Check(FormControlMove[] actual, params FormControlMove[] expected)
    {
        await Assert.That(actual.Length).IsEqualTo(expected.Length);
        for (var i = 0; i < actual.Length; i++)
        {
            await Assert.That(actual[i].Index).IsEqualTo(expected[i].Index);
            await Assert.That(actual[i].Position.OffsetFrom(expected[i].Position).Length).IsLessThan(1e-9);
        }
    }
}
