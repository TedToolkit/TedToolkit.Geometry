// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays engine/src/cmd/forms_prototype/pull.rs::tests from the source cage to the installed points.

using System.Collections.Immutable;

namespace TedToolkit.Geometry.Tests;

internal sealed class FormApplyPullParityTests
{
    [Test]
    public async Task Should_keep_the_signed_offset_of_every_installed_limit_point_over_the_plate()
    {
        // a_flat_fit_at_the_offset_is_reached. Surface edits select evaluated
        // points, while the independent proof covers the whole limit surface.
        var body = Box(new(-300, -300, -25), 600, 600, 20);
        var panel = Cage(FormCagePrimitive.Plane, 280, 4);
        var reply = Apply(body, panel, new(.5), 1);
        var fit = Fit(reply);
        await Assert.That(fit.Positions.Length).IsEqualTo(25);
        await Assert.That(fit.Positions.All(p => Math.Abs(p.Position.Z + 4.5) < 1e-7)).IsTrue();
        await Assert.That(fit.Affected?.Answer == FormClearanceAnswer.Kept).IsTrue();
        await Assert.That(fit.Rest).IsNull();
        await Assert.That(fit.Raised).IsEqualTo(0);
        await Assert.That(reply.LargestMove).IsEqualTo(4.5).Within(1e-7);
        await CheckRange(reply, .5);
        await Assert.That(panel.Controls[0].Z).IsEqualTo(0d);
        await Assert.That(reply.Cage == fit.Cage).IsTrue();
    }

    [Test]
    public async Task Should_leave_the_landed_corner_in_place_when_the_rest_of_its_support_breaks_the_offset()
    {
        // raises_that_do_not_reach_are_dropped. A broken final proof is a
        // valid report. Only an install failure would discard the first fit.
        var body = Box(new(-10, -10, -10), 20, 20, 20);
        var cage = Cage(FormCagePrimitive.Box, 18, 8);
        var reply = Apply(body, cage, new(1, Selection: [0]), 2);
        var fit = Fit(reply);
        await Assert.That(fit.Affected?.Answer == FormClearanceAnswer.Broken).IsTrue();
        await Assert.That(fit.Raised).IsEqualTo(0);
        await Assert.That(fit.Rounds).IsGreaterThan(0);
        await Assert.That(fit.Positions.Single().Index).IsEqualTo(0);
        await Assert.That(reply.Cage.Controls[1..].SequenceEqual(cage.Controls[1..])).IsTrue();
        await CheckRange(reply, 1);
        var p = fit.Positions[0].Position;
        var x = Math.Max(0, Math.Abs(p.X) - 10);
        var y = Math.Max(0, Math.Abs(p.Y) - 10);
        var z = Math.Max(0, Math.Abs(p.Z) - 10);
        await Assert.That(Math.Sqrt(x * x + y * y + z * z)).IsEqualTo(1d).Within(1e-6);
        await Assert.That(cage.Controls[0]).IsEqualTo(new Point3d(-9, -9, 9));
    }

    [Test]
    public async Task Should_count_the_actual_travel_to_an_offset_and_refuse_a_move_that_only_the_wrong_bound_would_admit()
    {
        // the_reach_is_how_far_a_point_goes, 2 mm above the top at z=0.
        var box = Box(new(-10, -10, -20), 20, 20, 20);
        var net = Cage(FormCagePrimitive.Box, 1, 1);
        var points = net.Controls.ToArray();
        points[0] = new(0, 0, 3);
        points[1] = new(2, 0, 4.5);
        var grid = new FormControlCage3d(points, net.Faces);
        var reply = Apply(box, grid, new(2, Selection: [0, 1], MaxDistance: 1.5), null, correct: false);
        await Assert.That(reply.LargestMove).IsEqualTo(1d).Within(1e-6);
        await CheckRange(reply, 2);
        await Assert.That(reply.Cage.Controls[0].Z).IsEqualTo(2d).Within(1e-6);
        await Assert.That(reply.Cage.Controls[1]).IsEqualTo(points[1]);
        var status = reply.Plan ?? throw new InvalidOperationException("The edit needs the projection plan.");
        await Assert.That(status.Landings.Single().Index).IsEqualTo(0);
        await Assert.That(status.Skipped.Single()).IsEqualTo(new FormCircularPullRejection(1, FormCircularPullSkip.OutOfReach));
        await Assert.That(Fit(reply).Rounds).IsEqualTo(0);

        foreach (var z in new[] { 1d, 10d })
        {
            points[0] = new(0, 0, z);
            var before = new FormControlCage3d(points, grid.Faces);
            await Assert.That(FormTargetPull.TryApplyPull(box, before, new(z == 1 ? 4 : 2, Selection: [0], MaxDistance: 1.5),
                null, out var refused)).IsFalse();
            await Assert.That(refused.Status).IsEqualTo(FormPullApplyStatus.NoLanding);
            await Assert.That(refused.Cage == before && refused.Fit is null && !refused.Distance.HasValue).IsTrue();
            await Assert.That(refused.Plan?.Skipped.Single().Reason == FormCircularPullSkip.OutOfReach).IsTrue();
            await Assert.That(before.Controls[0].Z).IsEqualTo(z);
        }
    }

    [Test]
    public async Task Should_hold_one_frozen_control_and_return_the_same_installed_edit_as_picking_only_its_neighbours()
    {
        // a_frozen_point_is_not_pulled. Locate the central control from its
        // position, since primitive IDs follow first face use.
        var plate = Box(new(-20, -20, 5), 40, 40, 2);
        var grid = Cage(FormCagePrimitive.Plane, 10, 2);
        var source = grid.Controls.ToArray();
        var middle = Array.IndexOf(source, default(Point3d));
        var others = Enumerable.Range(0, 9).Where(i => i != middle).ToImmutableArray();
        var protectedPull = Apply(plate, grid, new(Frozen: [middle]), null);
        var explicitPull = Apply(plate, grid, new(Selection: others), null);
        await Assert.That(Fit(protectedPull).Positions.Select(p => p.Index).SequenceEqual(others)).IsTrue();
        await Assert.That(Fit(protectedPull).Positions.SequenceEqual(Fit(explicitPull).Positions)).IsTrue();
        await Assert.That(Fit(protectedPull).Affected == Fit(explicitPull).Affected).IsTrue();
        await Assert.That(protectedPull.Cage.Controls.SequenceEqual(explicitPull.Cage.Controls)).IsTrue();
        await Assert.That(protectedPull.LargestMove).IsEqualTo(5d).Within(1e-6);
        await Assert.That(protectedPull.Distance == explicitPull.Distance).IsTrue();
        await Assert.That(protectedPull.Plan?.Skipped.Single() == new FormCircularPullRejection(middle, FormCircularPullSkip.Frozen))
            .IsTrue();
        await Assert.That(protectedPull.Cage.Controls[middle]).IsEqualTo(source[middle]);
        foreach (var id in others)
            await Assert.That(protectedPull.Cage.Controls[id].Z).IsEqualTo(5d).Within(1e-6);
        await Assert.That(FormTargetPull.TryApplyPull(plate, grid, new(Selection: [middle], Frozen: [middle]),
            null, out var pinned)).IsFalse();
        await Assert.That(pinned.Plan?.Refusal == FormPullRefusal.Frozen).IsTrue();
        await Assert.That(pinned.Cage == grid).IsTrue();
    }

    [Test]
    public async Task Should_launch_a_surface_pick_at_the_limit_but_keep_the_original_control_normal()
    {
        var plate = Box(new(-100, -100, 5), 200, 200, 2);
        var plane = Cage(FormCagePrimitive.Plane, 40, 4);
        var points = plane.Controls.ToArray();
        var center = Array.FindIndex(points, p => p.X == 0 && p.Y == 0);
        var pick = Array.FindIndex(points, p => p.X == 10 && p.Y == 0);
        points[center] = new(0, 0, 6);
        var bump = new FormControlCage3d(points, plane.Faces);
        if (!CatmullClarkSubdivision3d.TryEvaluateLimitVertices(bump, out var before))
            throw new InvalidOperationException("Invalid source preview.");
        var reply = Apply(plate, bump, new(Selection: [pick], AlongNormals: true), 0, correct: false);
        var fit = Fit(reply);
        var fitted = fit.Positions.Single().Position;
        var launch = before[pick];
        // form_cage.rs::control_normals adds the full triangle fan of each
        // incident quad. Only the two western quads are tilted.
        // Each adds 60 in X, while all four add 200 in Z. Use the measured
        // rise to the plate and this original control slope, 120/800.
        var dx = (120d / 800) * (5 - launch.Z);
        await Assert.That(fitted.X).IsEqualTo(launch.X + dx).Within(1e-6);
        await Assert.That(fitted.Y).IsEqualTo(launch.Y).Within(1e-6);
        await Assert.That(fitted.Z).IsEqualTo(5d).Within(1e-6);
        await Assert.That(reply.LargestMove).IsEqualTo(Math.Sqrt(dx * dx + (5 - launch.Z) * (5 - launch.Z))).Within(1e-6);
        await Assert.That(reply.Cage.Controls[center]).IsEqualTo(points[center]);
        await Assert.That(reply.Cage.Controls[pick]).IsNotEqualTo(fitted);
        await Assert.That(reply.Plan?.Directions.Single().HasValue == true).IsTrue();
        await Assert.That(points[pick].Z).IsEqualTo(0d);
    }

    [Test]
    public async Task Should_bound_the_response_after_projection_and_before_accepting_any_part_of_an_edit()
    {
        var body = Box(new(-20, -20, 5), 40, 40, 2);
        var many = Cage(FormCagePrimitive.Plane, 16, 16);
        // 289 candidates are legal. The hard bound only counts successful landings.
        await Assert.That(FormTargetPull.TryApplyPull(body, many, new(), 0, out var count)).IsFalse();
        await Assert.That(count.Status).IsEqualTo(FormPullApplyStatus.SurfacePointLimit);
        await Assert.That(count.Plan?.Landings.Length ?? 0).IsEqualTo(289);
        await Assert.That(count.Cage == many && count.Fit is null).IsTrue();
        var requested = Enumerable.Range(0, 125).ToImmutableArray();
        await Assert.That(FormTargetPull.TryApplyPull(body, many, new(Selection: requested), 3, out var work)).IsFalse();
        await Assert.That(work.Status).IsEqualTo(FormPullApplyStatus.ResponseBudget);
        await Assert.That(work.Plan?.Landings.Length ?? 0).IsEqualTo(125);
        await Assert.That(work.Cage == many && work.LargestMove == 0).IsTrue();

        var small = Cage(FormCagePrimitive.Plane, 10, 2);
        await Assert.That(FormTargetPull.TryApplyPull(body, small, new(), 1, out var unsupported,
            cornerSharpness: [1])).IsFalse();
        await Assert.That(unsupported.Status).IsEqualTo(FormPullApplyStatus.PreviewUnavailable);
        await Assert.That(unsupported.Cage == small && unsupported.Plan is null).IsTrue();
        await Assert.That(() => FormTargetPull.TryApplyPull(body, small, new(), 5, out _)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => FormTargetPull.TryApplyPull(body, small, new(Selection: [1, 1]), null, out _))
            .Throws<ArgumentException>();
        await Assert.That(() => FormTargetPull.TryApplyPull(body, small, new(), 1, out _, cancellationToken: new(true)))
            .Throws<OperationCanceledException>();
        await Assert.That(small.Controls[0].Z).IsEqualTo(0d);
    }

    private static FormAppliedPull Apply(Brep body, FormControlCage3d input, FormCircularPullOptions options, int? levels,
        bool correct = true)
    {
        if (!FormTargetPull.TryApplyPull(body, input, options, levels, out var result, correct))
            throw new InvalidOperationException($"Edit refused at {result.Status}.");
        return result;
    }

    private static FormPullFit Fit(FormAppliedPull result) =>
        result.Fit ?? throw new InvalidOperationException("The proposal needs a fitted cage.");

    private static async Task CheckRange(FormAppliedPull reply, double expected)
    {
        var range = reply.Distance ?? throw new InvalidOperationException("Expected resolved final distances.");
        await Assert.That(range.Minimum).IsEqualTo(expected).Within(1e-6);
        await Assert.That(range.Maximum).IsEqualTo(expected).Within(1e-6);
    }

    private static FormControlCage3d Cage(FormCagePrimitive kind, double size, int spans) =>
        FormControlCage3d.TryCreatePrimitive(kind, new(new(size, size, size), (spans, spans, spans)), out var cage)
            ? cage : throw new InvalidOperationException("A base cage is required.");

    private static Brep Box(Point3d corner, double x, double y, double z) =>
        BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(corner.X, corner.Y, corner.Z)), x, y, z);
}
