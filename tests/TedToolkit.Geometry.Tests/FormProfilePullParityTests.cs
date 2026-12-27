// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays engine/src/cmd/forms_prototype/pull.rs::the_fixed_rim_of_a_form_surface_is_not_pulled.

namespace TedToolkit.Geometry.Tests;

internal sealed class FormProfilePullParityTests
{
    [Test]
    public async Task Should_pull_the_middle_guide_of_an_eight_mm_chart_and_report_the_eight_locked_controls()
    {
        var grid = Chart(2, 2);
        var plate = Plate();
        int[] fixedRim = [0, 1, 2, 3, 5, 6, 7, 8];

        await Assert.That(FormTargetPull.TryPullProfile(plate, grid, 2, 2, new(Selection: [0, 2]), out var rim)).IsFalse();
        await Assert.That(rim.Plan.Refusal).IsEqualTo(FormPullRefusal.FixedRim);
        await Assert.That(rim.Plan.Skipped.Select(s => s.Index).SequenceEqual([0, 2])).IsTrue();
        await Assert.That(rim.Cage == grid && rim.Plan.Landings.IsEmpty && !rim.Clearance.HasValue).IsTrue();

        await Assert.That(FormTargetPull.TryPullProfile(plate, grid, 2, 2, new(), out var fit)).IsTrue();
        await Assert.That(fit.Plan.Landings.Single().Index).IsEqualTo(4);
        await Assert.That(fit.Plan.Skipped.Select(s => s.Index).SequenceEqual(fixedRim)).IsTrue();
        await Assert.That(fit.Plan.Skipped.All(s => s.Reason == FormCircularPullSkip.Locked)).IsTrue();
        await Assert.That(fit.Cage.Controls[4].Z).IsEqualTo(5d).Within(1e-6);
        await Assert.That(fit.LargestMove).IsEqualTo(5d).Within(1e-6);
        await Assert.That(grid.Controls[4].Z).IsEqualTo(0d);
        foreach (var id in fixedRim)
            await Assert.That(fit.Cage.Controls[id]).IsEqualTo(grid.Controls[id]);
        var check = fit.Clearance ?? throw new InvalidOperationException("The placement must report its construction type.");
        await Assert.That(check.Verdict).IsEqualTo(FormPullVerdict.NotMeasured);
        await Assert.That(check.Reason).IsEqualTo(FormPullReason.FormKind);
        await Assert.That(check.Reached).IsFalse();
        var distances = fit.Distance ?? throw new InvalidOperationException("Expected the support foot.");
        await Assert.That(distances.Minimum).IsEqualTo(0d).Within(1e-6);
        await Assert.That(distances.Maximum).IsEqualTo(0d).Within(1e-6);

        await Assert.That(FormTargetPull.TryPullProfile(plate, grid, 2, 2,
            new(Selection: [0, 4], Frozen: [4]), out var both)).IsFalse();
        await Assert.That(both.Plan.Refusal).IsEqualTo(FormPullRefusal.FixedAndFrozen);
        await Assert.That(both.Plan.Skipped.Select(s => s.Reason).SequenceEqual(
            [FormCircularPullSkip.Locked, FormCircularPullSkip.Frozen])).IsTrue();
        await Assert.That(both.Cage == grid && both.Plan.Landings.IsEmpty).IsTrue();
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_use_row_major_guides_and_prioritise_the_rim_over_freezing_in_both_windings(bool reverse)
    {
        var grid = Chart(3, 2, reverse);
        var plate = Plate();
        var options = new FormCircularPullOptions(1, Selection: [6, 11, 9, 4, 5], AlongNormals: true, Frozen: [11, 4]);
        await Assert.That(FormTargetPull.TryPullProfile(plate, grid, 3, 2, options, out var fit)).IsTrue();
        await Assert.That(fit.Plan.Landings.Select(m => m.Index).SequenceEqual([6, 5])).IsTrue();
        await Assert.That(fit.Plan.Skipped.Select(s => s.Index).SequenceEqual([11, 9, 4])).IsTrue();
        await Assert.That(fit.Plan.Skipped.All(s => s.Reason == FormCircularPullSkip.Locked)).IsTrue();
        foreach (var id in new[] { 5, 6 })
            await Assert.That(fit.Cage.Controls[id].Z).IsEqualTo(4d).Within(1e-6);
        await Assert.That(fit.Clearance?.Offset ?? 0).IsEqualTo(1d);

        await Assert.That(FormTargetPull.TryPullProfile(plate, grid, 3, 2,
            new(Selection: [5], Frozen: [5]), out var frozen)).IsFalse();
        await Assert.That(frozen.Plan.Refusal).IsEqualTo(FormPullRefusal.Frozen);
        await Assert.That(frozen.Cage == grid).IsTrue();
    }

    [Test]
    public async Task Should_plan_unrelated_controls_in_pick_order_and_keep_the_failure_stage()
    {
        var grid = Chart(2, 2);
        var target = Plate();
        // Without a profile, the author can also select the rim. Each pick is independent.
        await Assert.That(FormTargetPull.TryPlanControls(target, grid,
            new(Selection: [8, 0, 4], Frozen: [0]), out var leaders)).IsTrue();
        await Assert.That(leaders.Landings.Select(m => m.Index).SequenceEqual([8, 4])).IsTrue();
        await Assert.That(leaders.Directions.All(d => !d.HasValue)).IsTrue();
        await Assert.That(leaders.Skipped.Single()).IsEqualTo(new FormCircularPullRejection(0, FormCircularPullSkip.Frozen));

        await Assert.That(FormTargetPull.TryPlanControls(target, grid,
            new(Selection: [4], MaxDistance: 4), out var shortWalk)).IsFalse();
        await Assert.That(shortWalk.Refusal).IsEqualTo(FormPullRefusal.OutOfReach);
        await Assert.That(FormTargetPull.TryPlanControls(target, grid,
            new(Selection: [4], Direction: new(0, 0, 1), MaxDistance: 4), out var shortLine)).IsFalse();
        await Assert.That(shortLine.Refusal).IsEqualTo(FormPullRefusal.NoLanding);
        await Assert.That(shortLine.Skipped.Single().Reason).IsEqualTo(FormCircularPullSkip.OutOfReach);

        await Assert.That(FormTargetPull.TryPlanControls(target, grid,
            new(Selection: [4], Direction: new(1, 0, 0)), out var miss)).IsFalse();
        await Assert.That(miss.Refusal).IsEqualTo(FormPullRefusal.NoCrossing);
        await Assert.That(FormTargetPull.TryPlanControls(target, grid,
            new(Selection: [4], Faces: [new(1)], Direction: new(0, 0, 1)), out var blocked)).IsFalse();
        await Assert.That(blocked.Refusal).IsEqualTo(FormPullRefusal.Occluded);
        await Assert.That(grid.Controls[4].Z).IsEqualTo(0d);
    }

    [Test]
    public async Task Should_validate_the_saved_grid_before_binding_fixed_stations_and_publish_no_cancelled_edit()
    {
        var target = Plate();
        var grid = Chart(2, 2);
        var faces = grid.Faces.ToArray();
        faces[1] = new(4, 5, 2, 1);
        var mixed = new FormControlCage3d(grid.Controls, faces);
        await Assert.That(() => FormTargetPull.TryPullProfile(target, mixed, 2, 2, new(), out _)).Throws<ArgumentException>();
        await Assert.That(() => FormTargetPull.TryPullProfile(target, grid, 2, 1, new(), out _)).Throws<ArgumentException>();
        await Assert.That(() => FormTargetPull.TryPullProfile(target, grid, 17, 1, new(), out _)).Throws<ArgumentException>();
        await Assert.That(() => FormTargetPull.TryPlanControls(target, grid, new(Selection: [4, 4]), out _))
            .Throws<ArgumentException>();
        await Assert.That(() => FormTargetPull.TryPullProfile(target, grid, 2, 2, new(), out _, new(true)))
            .Throws<OperationCanceledException>();

        var strip = Chart(1, 4);
        await Assert.That(FormTargetPull.TryPullProfile(target, strip, 1, 4, new(), out var fixedStrip)).IsFalse();
        await Assert.That(fixedStrip.Plan.Refusal).IsEqualTo(FormPullRefusal.FixedRim);
        await Assert.That(fixedStrip.Plan.Skipped.Length).IsEqualTo(10);
        await Assert.That(strip.Controls[4].Z).IsEqualTo(0d);
    }

    private static Brep Plate()
    {
        if (!Frame3d.TryCreate(new(-4, -4, 5), new(1, 0, 0), new(0, 1, 0), out var frame))
            throw new InvalidOperationException("Expected a horizontal target.");
        return BrepPrimitives.CreateBox(frame, 8, 8, 1);
    }

    private static FormControlCage3d Chart(int u, int v, bool reverse = false)
    {
        var points = new Point3d[(u + 1) * (v + 1)];
        var faces = new CageQuad[u * v];
        for (var y = 0; y <= v; y++)
        for (var x = 0; x <= u; x++)
        {
            var a = y * (u + 1) + x;
            points[a] = new(-4 + 8d * x / u, -4 + 8d * y / v, 0);
            if (x < u && y < v)
                faces[y * u + x] = reverse ? new(a + u + 1, a + u + 2, a + 1, a) : new(a, a + 1, a + u + 2, a + u + 1);
        }
        return new(points, faces);
    }
}
