// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays engine/src/cmd/forms_prototype/pull.rs::{grid_under_a_plate,
// on_a_refined_form_a_frozen_finer_point_stays_and_the_coarse_one_is_pulled,
// with_symmetry_one_point_of_each_pair_is_pulled_and_partners_follow}.
// The additional rigid-placement and junction witnesses exercise pull()'s source and station frames.

namespace TedToolkit.Geometry.Tests;

internal sealed class FormRefinedApplyParityTests
{
    [Test]
    public async Task Should_preserve_the_frozen_finer_point_and_report_only_the_installed_coarse_leader()
    {
        var root = Net();
        var history = Split();
        var layout = Before(root, history);
        var coarse = root.Faces[0].D;
        var fine = layout.Evaluator.Faces[3][1];
        await Assert.That(coarse).IsEqualTo(3);
        await Assert.That(fine).IsEqualTo(12);
        var start = layout.Evaluator.Controls[coarse];
        var hold = layout.Evaluator.Controls[fine];
        var plate = Plate();
        var direct = Pull(plate, root, history, new(Selection: [coarse]));
        var reply = Pull(plate, root, history, new(Selection: [coarse, fine], Frozen: [fine]));
        var fit = Installed(reply);
        var plan = ReadPlan(reply);
        await Assert.That(plan.Skipped.Single()).IsEqualTo(new FormCircularPullRejection(fine, FormCircularPullSkip.Frozen));
        await Assert.That(plan.Landings.Single().Index).IsEqualTo(coarse);
        await Assert.That(reply.Positions.Single().Index).IsEqualTo(coarse);
        await Close(reply.Positions[0].Position, start with { Z = 5 });
        await Assert.That(fit.Layout.Evaluator.Controls[fine]).IsEqualTo(hold);
        await Assert.That(Installed(direct).Layout.Evaluator.Controls[fine].Z).IsEqualTo(10d / 3).Within(1e-9);
        await Assert.That(fit.Levels[0].Details.Single().Index).IsEqualTo(coarse);
        await Assert.That(fit.Levels[1].Details.Single().Index).IsEqualTo(fine);
        await Assert.That(fit.Levels[1].Details.Single().Offset.Z).IsEqualTo(-10d / 3).Within(1e-8);
        await Assert.That(fit.Clearance.Verdict).IsEqualTo(FormPullVerdict.NotMeasured);
        await Assert.That(fit.Clearance.Reason).IsEqualTo(FormPullReason.FormKind);
        await Assert.That(fit.Clearance.Reached).IsFalse();
        await Assert.That(reply.LargestMove).IsEqualTo(5d).Within(1e-7);
        await Range(reply, 0, 0);
        await Assert.That(history.Levels.IsDefault).IsTrue();
        await Assert.That(root.Controls[coarse].Z).IsEqualTo(0d);
        await Assert.That(layout.Evaluator.Controls[coarse]).IsEqualTo(start);
    }

    [Test]
    public async Task Should_cast_along_the_long_logical_side_even_when_picking_the_limit_at_its_junction()
    {
        var root = Net();
        var flat = Split();
        var first = Before(root, flat);
        var junction = first.Evaluator.Faces[1][1];
        var lifted = first.Evaluator.Faces[0][2];
        var history = flat with { Levels = [default, new([new(lifted, new(0, 0, 6))])] };
        var layout = Before(root, history);
        var net = layout.Evaluator;
        await Assert.That(layout.Charts[1].Boundary.Length).IsEqualTo(5);
        await Assert.That(layout.Charts[1].Boundary.Contains(junction)).IsTrue();
        await Assert.That(net.Controls[junction]).IsEqualTo(new Point3d(0, -2.5, 0));
        var start = Limit(net, junction);
        await Assert.That(start.Z).IsEqualTo(6d / 9).Within(1e-10);

        // The two fine western cells each add (15, ±15, 12.5).
        // The unsplit eastern chart contributes its complete 43.75 fan,
        // including the T station, instead of the two touching sub-quads.
        var normal = Unit(30, 0, 68.75);
        var proposal = Pull(Plate(), root, history, new(Selection: [junction], AlongNormals: true), surface: true);
        var ray = ReadPlan(proposal).Directions.Single() ?? throw new InvalidOperationException("Missing logical normal.");
        await Assert.That(ray.Subtract(normal).Length).IsLessThan(1e-10);
        var expected = new Point3d(start.X + (5 - start.Z) * (30 / 68.75), start.Y, 5);
        var fit = Installed(proposal);
        await Close(proposal.Positions.Single().Position, expected);
        await Close(Limit(fit.Layout.Evaluator, junction), expected);
        await Assert.That(proposal.LargestMove).IsEqualTo(expected.OffsetFrom(start).Length).Within(1e-6);
        await Assert.That(fit.Layout.Evaluator.Controls[junction].Z).IsGreaterThan(5d);
        await Assert.That(fit.Levels[0].Details.IsDefaultOrEmpty).IsTrue();
        await Assert.That(fit.Levels[1].Details.Single(d => d.Index == lifted).Offset.Z).IsEqualTo(6d);
    }

    [Test]
    public async Task Should_keep_pick_order_in_model_space_and_install_only_local_details_on_a_rotated_grid()
    {
        var root = Net();
        var history = Split();
        var layout = Before(root, history);
        var frame = Frame3d.Identity.Rotate(new(1, 0, 0), Math.PI / 2).Translate(new(100, 5, -10));
        var body = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(70, -2, -30)), 60, 2, 40);
        var pick = new FormCircularPullOptions(1, Selection: [8, 0, 2, 1], Direction: new(0, -2, 0), Frozen: [0, 1]);
        var reply = Pull(body, root, history, pick, frame: frame);
        var fit = Installed(reply);
        await Assert.That(reply.Positions.Select(p => p.Index).SequenceEqual([8, 2])).IsTrue();
        await Assert.That(ReadPlan(reply).Skipped.Select(entry => entry.Index).SequenceEqual([0, 1])).IsTrue();
        foreach (var (id, station) in reply.Positions)
        {
            var local = layout.Evaluator.Controls[id] with { Z = 4 };
            await Close(station, frame.ToWorld(local));
            await Close(fit.Layout.Evaluator.Controls[id], local);
            await Close(fit.Positions.Single(p => p.Index == id).Position, local);
            await Close(ReadPlan(reply).Landings.Single(p => p.Index == id).Position, station);
        }
        await Assert.That(reply.LargestMove).IsEqualTo(4d).Within(1e-6);
        await Assert.That(fit.Clearance.Offset).IsEqualTo(1d);
        await Range(reply, 1, 1);
        foreach (var id in new[] { 0, 1 })
            await Close(fit.Layout.Evaluator.Controls[id], layout.Evaluator.Controls[id]);
    }

    [Test]
    public async Task Should_pick_visible_stations_only_by_default_and_refuse_an_edit_of_only_held_points()
    {
        var root = Net();
        var history = Split();
        var panel = Before(root, history);
        var visible = Enumerable.Range(0, panel.ControlLevels.Length).Where(i => panel.ControlLevels[i] >= 0).ToArray();
        await Assert.That(visible.Length).IsEqualTo(14);
        var all = Pull(Plate(), root, history, new());
        await Assert.That(all.Positions.Select(item => item.Index).SequenceEqual(visible)).IsTrue();
        await Assert.That(all.Positions.All(item => Math.Abs(item.Position.Z - 5) < 1e-6)).IsTrue();
        await Assert.That(Installed(all).Levels[0].Details.Length).IsEqualTo(9);
        await Range(all, 0, 0);

        var body = Plate();
        await Assert.That(FormTargetPull.TryApplyRefinedPull(body, root, history,
            new(Selection: [1, 4], Frozen: [4, 1]), 1, false, out var refused)).IsFalse();
        await Assert.That(refused.Status).IsEqualTo(FormPullApplyStatus.NoLanding);
        await Assert.That(ReadPlan(refused).Refusal).IsEqualTo(FormPullRefusal.Frozen);
        await Assert.That(refused.Fit is null && refused.Distance is null && refused.Positions.IsEmpty).IsTrue();
        var hidden = panel.ControlLevels.IndexOf(-1);
        await Assert.That(() => FormTargetPull.TryApplyRefinedPull(body, root, history,
            new(Selection: [hidden]), 0, false, out _)).Throws<ArgumentException>();
        await Assert.That(() => FormTargetPull.TryApplyRefinedPull(body, root, history,
            new(Selection: [1, 1]), 1, false, out _)).Throws<ArgumentException>();
        await Assert.That(() => FormTargetPull.TryApplyRefinedPull(body, root, history, new(Selection: []),
            1, true, out _)).Throws<ArgumentException>();
        await Assert.That(() => FormTargetPull.TryApplyRefinedPull(body, root, history, new(), 1, true, out _,
            cancellationToken: new(true))).Throws<OperationCanceledException>();
    }

    [Test]
    public async Task Should_choose_tied_orbit_leaders_by_pick_slot_then_report_only_their_installed_positions()
    {
        var root = Net();
        FormRefinedHistory history = new([new(0, 2, 2), new(1, 2, 2), new(2, 2, 2), new(3, 2, 2)]);
        var layout = Before(root, history);
        var low = layout.Evaluator;
        var quads = low.Faces.Select(c => new CageQuad(c[0], c[1], c[2], c[3])).ToArray();
        var cage = new FormControlCage3d(low.Controls.AsSpan(), quads);
        if (!FormCircularSymmetry3d.TryDerive(cage, default, new(0, 0, 1), 2, out var half))
            throw new InvalidOperationException("Missing half turn.");
        var top = root.Faces[3].C;
        var pole = root.Faces[0].C;
        var copy = half.Partners[top];
        var held = root.Faces[0].B;
        var pinned = half.Partners[held];
        var plate = Plate();
        // The target underside is horizontal and all starts are coplanar.
        // The first corner leads its equal-distance opposite, even when
        // partner IDs precede it in the sorted response.
        var edit = Pull(plate, root, history, new(Selection: [top, pole, copy, pinned], Frozen: [held],
            Direction: new(0, 0, 1)), turn: half);
        await Assert.That(edit.Positions.Select(p => p.Index).SequenceEqual([top, pole])).IsTrue();
        await Assert.That(ReadPlan(edit).Skipped.Single()).IsEqualTo(new FormCircularPullRejection(pinned,
            FormCircularPullSkip.Frozen));
        await Assert.That(Installed(edit).Layout.Evaluator.Controls[copy].Z).IsEqualTo(5d).Within(1e-7);
        await Assert.That(Installed(edit).Layout.Evaluator.Controls[held]).IsEqualTo(low.Controls[held]);
        await Assert.That(Installed(edit).Layout.Evaluator.Controls[pinned]).IsEqualTo(low.Controls[pinned]);
        await Assert.That(ReadPlan(edit).Skipped.Length).IsEqualTo(1);
        var reversed = Pull(plate, root, history, new(Selection: [copy, top, pole], Direction: new(0, 0, 1)), turn: half);
        await Assert.That(reversed.Positions.Select(p => p.Index).SequenceEqual([copy, pole])).IsTrue();
        await Range(edit, 0, 0);
    }

    [Test]
    public async Task Should_report_unavailable_and_budgeted_edits_without_exposing_a_partial_fit()
    {
        var plate = Plate();
        var root = Net(4);
        FormRefinedHistory source = new([new(0, 4, 4)]);
        var layout = Before(root, source);
        var picks = Enumerable.Range(0, layout.ControlLevels.Length).Where(i => layout.ControlLevels[i] >= 0).Take(31);
        await Assert.That(FormTargetPull.TryApplyRefinedPull(plate, root, source,
            new(Selection: [.. picks]), 4, false, out var work)).IsFalse();
        // 31 live columns at 2 × 16 × 4² × 4⁴ cost 4,063,232.
        await Assert.That(work.Status).IsEqualTo(FormPullApplyStatus.ResponseBudget);
        await Assert.That(work.Plan?.Landings.Length ?? 0).IsEqualTo(31);
        await Assert.That(work.Fit is null && work.Positions.IsEmpty && work.LargestMove == 0).IsTrue();
        // The original surface request is evaluable (65,536 preview
        // quads). The work refusal follows the picks, not the preview.
        await Assert.That(FormTargetPull.TryApplyRefinedPull(plate, root, source, new(),
            4, true, out var limitWork)).IsFalse();
        await Assert.That(limitWork.Status).IsEqualTo(FormPullApplyStatus.ResponseBudget);
        await Assert.That(limitWork.Plan?.Landings.Length ?? 0).IsEqualTo(46);
        await Assert.That(layout.ControlLevels.Count(level => level >= 0)).IsEqualTo(46);
        await Assert.That(limitWork.Fit is null && limitWork.Positions.IsEmpty).IsTrue();

        // 16 base faces at depth 4 give 4096 authored quads. Four more
        // refinements demand 1,048,576 child faces before the first pick.
        FormRefinedHistory tooDeep = new([new(0, 16, 16)]);
        await Assert.That(Before(root, tooDeep).Evaluator.Faces.Length).IsEqualTo(4096);
        await Assert.That(FormTargetPull.TryApplyRefinedPull(plate, root, tooDeep, new(),
            4, true, out var preview)).IsFalse();
        await Assert.That(preview.Status).IsEqualTo(FormPullApplyStatus.PreviewUnavailable);
        await Assert.That(preview.Plan is null && preview.Fit is null).IsTrue();
        await Assert.That(FormTargetPull.TryApplyRefinedPull(plate, root, source with { DeletedFaces = [16] },
            new(), 0, false, out var cut)).IsFalse();
        await Assert.That(cut.Fit is null && cut.Positions.IsEmpty).IsTrue();
        await Assert.That(FormTargetPull.TryApplyRefinedPull(plate, root, Split(), new(MaxDistance: 1),
            0, false, out var shortReach)).IsFalse();
        await Assert.That(ReadPlan(shortReach).Skipped.All(p => p.Reason == FormCircularPullSkip.OutOfReach)).IsTrue();
    }

    private static FormRefinedHistory Split() => new([new(0, 2, 2)]);

    private static FormControlCage3d Net(int spans = 2) =>
        FormControlCage3d.TryCreatePrimitive(FormCagePrimitive.Plane, new(new(10, 10, 1), (spans, spans, 1)), out var panel)
            ? panel : throw new InvalidOperationException("Expected a regular quad panel.");

    private static FormLevelLayout Before(FormControlCage3d root, FormRefinedHistory history) =>
        root.TryBuildLevelLayout(history.Splits.AsSpan(), out var layout, levels: history.Levels.AsSpan())
            ? layout : throw new InvalidOperationException("Missing initial displayed net.");

    private static FormRefinedAppliedPull Pull(Brep body, FormControlCage3d root, FormRefinedHistory history,
        FormCircularPullOptions options, bool surface = false, Frame3d frame = default, FormCircularSymmetry3d? turn = null) =>
        FormTargetPull.TryApplyRefinedPull(body, root, history, options, 1, surface, out var result, frame, turn)
            ? result : throw new InvalidOperationException($"Refused placement: {result.Status}.");

    private static Point3d Limit(CatmullClarkRefinement cage, int id) =>
        CatmullClarkSubdivision3d.TryEvaluateLimitVertices(cage.Controls.AsSpan(), cage.Faces.AsSpan(), out var limits)
            ? limits[id] : throw new InvalidOperationException("No preview stations.");

    private static FormLevelPullFit Installed(FormRefinedAppliedPull edit) =>
        edit.Fit ?? throw new InvalidOperationException("Missing replacement levels.");

    private static FormControlPullPlan ReadPlan(FormRefinedAppliedPull edit) =>
        edit.Plan ?? throw new InvalidOperationException("Missing leader plan.");

    private static Vector3d Unit(double x, double y, double z) =>
        new Vector3d(x, y, z).Divide(Math.Sqrt(x * x + y * y + z * z));

    private static Brep Plate() =>
        BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(-20, -20, 5)), 40, 40, 2);

    private static async Task Close(Point3d actual, Point3d expected) =>
        await Assert.That(actual.OffsetFrom(expected).Length).IsLessThan(1e-6);

    private static async Task Range(FormRefinedAppliedPull edit, double low, double high)
    {
        var range = edit.Distance ?? throw new InvalidOperationException("Missing station distances.");
        await Assert.That(range.Minimum).IsEqualTo(low).Within(1e-6);
        await Assert.That(range.Maximum).IsEqualTo(high).Within(1e-6);
    }
}
