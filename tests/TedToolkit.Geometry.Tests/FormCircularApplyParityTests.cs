// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays engine/src/cmd/forms_prototype/pull.rs::{pull,held,moved_points,place,levers}
// and its partner, frozen and installed-station checks on a quarter-turn orbit.

using System.Collections.Immutable;

namespace TedToolkit.Geometry.Tests;

internal sealed class FormCircularApplyParityTests
{
    [Test]
    public async Task Should_install_the_nearest_selected_orbit_and_preserve_the_refusals_of_the_other_picks()
    {
        var (cage, turn) = Panel(20);
        var body = Wall(0);
        // Only +X is 4 mm from the wall. Its three rotated partners move
        // with it even though they miss the requested initial reach.
        var picks = new FormCircularPullOptions(Selection: [3, 7, 5, 1, 4, 2], Frozen: [0]);
        var applied = Apply(body, cage, turn, picks);
        var fit = Read(applied);
        var plan = applied.Plan ?? throw new InvalidOperationException("Missing leader plan.");
        await Assert.That(plan.Landings.Single().Index).IsEqualTo(5);
        await Assert.That(plan.Skipped.Length).IsEqualTo(2);
        await Assert.That(plan.Skipped.Contains(new FormCircularPullRejection(4, FormCircularPullSkip.HeldOnAxis))).IsTrue();
        await Assert.That(plan.Skipped.Contains(new FormCircularPullRejection(2, FormCircularPullSkip.Frozen))).IsTrue();
        await Assert.That(fit.Positions.Single().Index).IsEqualTo(5);
        await Near(applied.Cage.Controls[5], new(16, 0, 20));
        await Near(applied.Cage.Controls[7], new(0, 16, 20));
        await Near(applied.Cage.Controls[3], new(-16, 0, 20));
        await Near(applied.Cage.Controls[1], new(0, -16, 20));
        foreach (var i in new[] { 0, 2, 4, 6, 8 })
            await Assert.That(applied.Cage.Controls[i]).IsEqualTo(cage.Controls[i]);
        await Assert.That(applied.LargestMove).IsEqualTo(4d).Within(1e-7);
        await Range(applied, 0, 0);
        await Assert.That(fit.Region.SequenceEqual([0, 1, 2, 3])).IsTrue();
        await Assert.That(fit.Affected?.Answer == FormClearanceAnswer.Broken).IsTrue();
        await Assert.That(fit.Rest).IsNull();
        await Assert.That(fit.Rounds).IsEqualTo(0);

        var limit = Apply(body, cage, turn, picks with { MaxDistance = 4.1 });
        await Assert.That(limit.Cage.Controls.SequenceEqual(applied.Cage.Controls)).IsTrue();
        var limited = limit.Plan ?? throw new InvalidOperationException("Missing reach diagnostics.");
        await Assert.That(limited.Skipped.Length).IsEqualTo(2);
        await Assert.That(limited.Skipped.Contains(new FormCircularPullRejection(2, FormCircularPullSkip.Frozen))).IsTrue();
        await Assert.That(limited.Skipped.Contains(new FormCircularPullRejection(4, FormCircularPullSkip.OutOfReach))).IsTrue();
        await Assert.That(cage.Controls[5]).IsEqualTo(new Point3d(20, 0, 20));
    }

    [Test]
    public async Task Should_report_the_installed_axis_foot_and_the_nearest_orbit_member_in_leader_order()
    {
        var (cage, turn) = Panel(20);
        var body = Wall(24);
        var edit = Apply(body, cage, turn, new(Selection: [3, 4, 7, 5, 1]));
        var fit = Read(edit);
        // The raw meeting is (14,0,24) for the pole. Re-read after projection
        // onto Z, and omit the remote -X copy from the reported distance range.
        await Near(edit.Plan!.Landings[0].Position, new(14, 0, 24));
        await Assert.That(fit.Positions.Select(move => move.Index).SequenceEqual([4, 5])).IsTrue();
        await Near(fit.Positions[0].Position, new(0, 0, 24));
        await Near(fit.Positions[1].Position, new(16, 0, 24));
        await Near(edit.Cage.Controls[3], new(-16, 0, 24));
        await Assert.That(edit.LargestMove).IsEqualTo(Math.Sqrt(32)).Within(1e-7);
        await Range(edit, 0, 14);
    }

    [Test]
    public async Task Should_solve_the_four_displayed_copies_from_the_limit_station_along_the_authored_control_normal()
    {
        // The four picks must have four incident quads. On a two-span
        // sheet they would be boundary controls with a crease limit mask.
        if (!FormControlCage3d.TryCreatePrimitive(FormCagePrimitive.Plane, new(new(40, 40, 1), (4, 4, 1)), out var panel))
            throw new InvalidOperationException("Expected a four-span sheet.");
        var points = panel.Controls.ToArray();
        var center = Array.IndexOf(points, default(Point3d));
        var east = Array.IndexOf(points, new Point3d(10, 0, 0));
        var north = Array.IndexOf(points, new Point3d(0, 10, 0));
        var west = Array.IndexOf(points, new Point3d(-10, 0, 0));
        var south = Array.IndexOf(points, new Point3d(0, -10, 0));
        points[center] = new(0, 0, 6);
        var cage = new FormControlCage3d(points, panel.Faces);
        if (!FormCircularSymmetry3d.TryDerive(cage, default, Up, 4, out var turn))
            throw new InvalidOperationException("Missing quarter-turn partners.");
        var body = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(-100, -100, 5)), 200, 200, 2);
        var edit = Apply(body, cage, turn, new(Selection: [east], AlongNormals: true), 0);
        var fit = Read(edit);
        var before = Limit(cage);
        var after = Limit(edit.Cage);
        // form_subdivision.rs::smooth_limit gives each axial neighbour
        // weight 1/9. The picked limit station therefore starts at Z=6/9.
        // form_cage.rs::control_normals sums every incident quad's fan:
        // two tilted and two level quads give 120/800 at the east control.
        var dx = (120d / 800) * (5 - before[east].Z);
        await Assert.That(turn.GetOrbit(east).SequenceEqual([east, north, west, south])).IsTrue();
        await Near(before[east], new(10, 0, 6d / 9));
        await Assert.That(before[east].Z).IsEqualTo(6d / 9).Within(1e-9);
        await Assert.That(dx).IsEqualTo(.65).Within(1e-9);
        await Assert.That(fit.Positions.Single().Index).IsEqualTo(east);
        await Near(fit.Positions[0].Position, new(10 + dx, 0, 5));
        await Near(after[east], new(10 + dx, 0, 5));
        await Near(after[north], new(0, 10 + dx, 5));
        await Near(after[west], new(-10 - dx, 0, 5));
        await Near(after[south], new(0, -10 - dx, 5));
        await Assert.That(edit.Cage.Controls[center]).IsEqualTo(cage.Controls[center]);
        await Assert.That(edit.Cage.Controls[east]).IsNotEqualTo(after[east]);
        await Assert.That(edit.LargestMove).IsEqualTo(double.Hypot(dx, 5 - before[east].Z)).Within(1e-6);
        await Range(edit, 0, 0);
    }

    [Test]
    public async Task Should_keep_all_nine_stations_on_the_offset_under_three_leaders_and_certify_the_whole_panel()
    {
        var (cage, turn) = Panel(20);
        var body = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(-100, -100, 0)), 200, 200, 5);
        var edit = Apply(body, cage, turn, new(1, Selection: [8, 7, 4], Direction: Up), 1, true);
        var fit = Read(edit);
        await Assert.That(fit.Positions.Select(p => p.Index).SequenceEqual([8, 7, 4])).IsTrue();
        foreach (var station in Limit(edit.Cage))
            await Assert.That(station.Z).IsEqualTo(6d).Within(1e-6);
        await Assert.That(fit.Affected?.Answer == FormClearanceAnswer.Kept).IsTrue();
        await Assert.That(fit.Rest).IsNull();
        await Assert.That(fit.Raised).IsEqualTo(0);
        await Assert.That(edit.LargestMove).IsEqualTo(14d).Within(1e-6);
        await Range(edit, 1, 1);
    }

    [Test]
    public async Task Should_charge_the_solver_for_every_partner_even_when_only_the_leaders_were_picked()
    {
        var body = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(-40, -40, 5)), 80, 80, 2);
        if (!FormControlCage3d.TryCreatePrimitive(FormCagePrimitive.Plane, new(new(16, 16, 1), (16, 16, 1)), out var net) ||
            !FormCircularSymmetry3d.TryDerive(net, default, Up, 4, out var turn))
            throw new InvalidOperationException("Expected a four-sector sheet.");

        // 72 full orbits and a pole count as 289 stations, not 73.
        await Assert.That(FormTargetPull.TryApplyCircularPull(body, net, turn, new(), 0, out var count)).IsFalse();
        await Assert.That(count.Status).IsEqualTo(FormPullApplyStatus.SurfacePointLimit);
        await Assert.That(count.Plan?.Landings.Length ?? 0).IsEqualTo(73);
        await Assert.That(count.Cage == net && count.Fit is null && count.Distance is null).IsTrue();

        // 32 distinct leaders already cost 128 × 2 × 256 × 4³.
        var ids = Enumerable.Range(0, net.Controls.Length).Where(i => turn.GetOrbit(i) is { Length: 4 } orbit && orbit.Min() == i)
            .Take(32).ToImmutableArray();
        await Assert.That(FormTargetPull.TryApplyCircularPull(body, net, turn, new(Selection: ids), 3, out var work)).IsFalse();
        await Assert.That(work.Status).IsEqualTo(FormPullApplyStatus.ResponseBudget);
        await Assert.That(work.Plan?.Landings.Length ?? 0).IsEqualTo(32);
        await Assert.That(work.Cage == net && work.Fit is null && work.LargestMove == 0).IsTrue();
    }

    [Test]
    public async Task Should_keep_the_input_on_a_frozen_orbit_and_reject_a_stale_binding_before_preview()
    {
        var (cage, turn) = Panel(20);
        var body = Wall(0);
        await Assert.That(FormTargetPull.TryApplyCircularPull(body, cage, turn,
            new(Selection: [5, 1], Frozen: [7]), null, out var pinned)).IsFalse();
        await Assert.That(pinned.Status).IsEqualTo(FormPullApplyStatus.NoLanding);
        await Assert.That(pinned.Plan?.Refusal == FormPullRefusal.Frozen).IsTrue();
        await Assert.That(pinned.Cage == cage && pinned.Fit is null && pinned.Distance is null).IsTrue();
        var bad = cage.Controls.ToArray();
        bad[1] = new(bad[1].X, bad[1].Y, 30);
        var stale = new FormControlCage3d(bad, cage.Faces);
        await Assert.That(() => FormTargetPull.TryApplyCircularPull(body, stale, turn, new(), 1, out _,
            cornerSharpness: [1])).Throws<ArgumentException>();
        await Assert.That(() => FormTargetPull.TryApplyCircularPull(body, cage, turn, new(), 1, out _,
            cancellationToken: new(true))).Throws<OperationCanceledException>();
    }

    private static readonly Vector3d Up = new(0, 0, 1);

    private static (FormControlCage3d Cage, FormCircularSymmetry3d Turn) Panel(double z)
    {
        const double step = 20;
        var points = new Point3d[9];
        for (var i = 0; i < points.Length; i++)
            points[i] = new((i % 3 - 1) * step, (i / 3 - 1) * step, z);
        var cage = new FormControlCage3d(points, [new(0, 1, 4, 3), new(1, 2, 5, 4), new(3, 4, 7, 6), new(4, 5, 8, 7)]);
        return FormCircularSymmetry3d.TryDerive(cage, default, Up, 4, out var turn)
            ? (cage, turn) : throw new InvalidOperationException("No quarter turn.");
    }

    private static Brep Wall(double baseZ) =>
        BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(14, -2, baseZ)), 2, 4, 30);

    private static FormAppliedPull Apply(Brep body, FormControlCage3d grid, FormCircularSymmetry3d turn,
        FormCircularPullOptions options, int? levels = null, bool correct = false) =>
        FormTargetPull.TryApplyCircularPull(body, grid, turn, options, levels, out var result, correct)
            ? result : throw new InvalidOperationException($"Unexpected refusal: {result.Status}.");

    private static FormPullFit Read(FormAppliedPull edit) =>
        edit.Fit ?? throw new InvalidOperationException("Expected a complete installation.");

    private static Point3d[] Limit(FormControlCage3d grid) =>
        CatmullClarkSubdivision3d.TryEvaluateLimitVertices(grid, out var points) ? points :
            throw new InvalidOperationException("An evaluable source was expected.");

    private static async Task Near(Point3d actual, Point3d expected) =>
        await Assert.That(actual.OffsetFrom(expected).Length).IsLessThan(1e-6);

    private static async Task Range(FormAppliedPull result, double minimum, double maximum)
    {
        var range = result.Distance ?? throw new InvalidOperationException("The leaders need a complete read-back.");
        await Assert.That(range.Minimum).IsEqualTo(minimum).Within(1e-6);
        await Assert.That(range.Maximum).IsEqualTo(maximum).Within(1e-6);
    }
}
