// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays engine/src/cmd/forms_prototype/pull.rs::tests::{grid_under_a_plate,
// on_a_refined_form_a_frozen_finer_point_stays_and_the_coarse_one_is_pulled}.
// The public fit consumes only the successful leaders after freeze and partner selection.

namespace TedToolkit.Geometry.Tests;

internal sealed class FormLevelPullParityTests
{
    [Test]
    public async Task Should_land_the_coarse_control_of_the_refined_grid_and_hold_its_frozen_follower()
    {
        var body = Plate();
        var root = Grid();
        FormFaceRefinement[] splits = [new(0, 2, 2)];
        FormCageLevel[] levels = [default, default];
        var layout = Read(root, splits, levels);
        // The authored response chooses the last coarse/fine pair tied
        // at the maximum. The edge point on the open rim follows by 1/2.
        var coarse = root.Faces[0].D;
        var fine = layout.Evaluator.Faces[3][1];
        await Assert.That(coarse).IsEqualTo(3);
        await Assert.That(fine).IsEqualTo(12);
        await Assert.That(layout.ControlLevels[coarse]).IsEqualTo(0);
        await Assert.That(layout.ControlLevels[fine]).IsEqualTo(1);
        var start = layout.Evaluator.Controls[coarse];
        var held = layout.Evaluator.Controls[fine];
        FormControlMove[] landed = [new(coarse, Land(body, start, 0))];
        var free = Fit(body, root, splits, levels, landed, 0, false);
        await Assert.That(free.Layout.Evaluator.Controls[fine].Z).IsEqualTo(10d / 3).Within(1e-9);

        var fit = Fit(body, root, splits, levels, landed, 0, false, [fine]);
        var after = fit.Layout.Evaluator;
        await Assert.That(fit.Positions.Single().Index).IsEqualTo(coarse);
        await Assert.That(fit.Positions[0].Position).IsEqualTo(after.Controls[coarse]);
        await Assert.That(fit.Positions[0].Position.OffsetFrom(new(start.X, start.Y, 5)).Length).IsLessThan(1e-6);
        await Assert.That(after.Controls[fine]).IsEqualTo(held);
        await Assert.That(fit.Levels[0].Details.Single().Index).IsEqualTo(coarse);
        await Assert.That(fit.Levels[1].Details.Single().Index).IsEqualTo(fine);
        await Assert.That(fit.Levels[1].Details.Single().Offset.Z).IsEqualTo(-10d / 3).Within(1e-8);
        await Assert.That(fit.Clearance.Verdict).IsEqualTo(FormPullVerdict.NotMeasured);
        await Assert.That(fit.Clearance.Reason).IsEqualTo(FormPullReason.FormKind);
        await Assert.That(fit.Clearance.Reached).IsFalse();
        await Assert.That(fit.Clearance.Offset).IsEqualTo(0d);
        await Assert.That(levels[0].Details.IsDefault).IsTrue();
        await Assert.That(levels[1].Details.IsDefault).IsTrue();
        await Assert.That(root.Controls[coarse].Z).IsEqualTo(0d);
    }

    [Test]
    public async Task Should_report_the_installed_limit_station_and_keep_the_fine_control_in_cage_space()
    {
        var body = Plate();
        var root = Grid();
        FormFaceRefinement[] splits = [new(0, 2, 2)];
        FormCageLevel[] levels = [default, new([new(21, new(0, 0, .25))])];
        var layout = Read(root, splits, levels);
        var corner = root.Faces[0].A;
        var edge = layout.Evaluator.Faces[0][1];
        var before = Limit(layout.Evaluator, corner);
        var goal = Land(body, before, 1);
        var fit = Fit(body, root, splits, levels, [new(corner, goal)], 1, true, [edge]);
        var edited = fit.Layout.Evaluator;
        var at = fit.Positions.Single().Position;
        await Assert.That(at.Z).IsEqualTo(4d).Within(1e-6);
        await Assert.That(at.OffsetFrom(Limit(edited, corner)).Length).IsLessThan(1e-9);
        await Assert.That(edited.Controls[edge].OffsetFrom(layout.Evaluator.Controls[edge]).Length).IsLessThan(1e-9);
        await Assert.That(edited.Controls[corner].Z).IsGreaterThan(at.Z);
        await Assert.That(fit.Levels[0].Details.Single().Offset.Z).IsEqualTo(48d / 7).Within(1e-7);
        await Assert.That(fit.Levels[1].Details[0]).IsEqualTo(levels[1].Details[0]);
        await Assert.That(fit.Levels[1].Details[1].Offset.Z).IsEqualTo(-24d / 7).Within(1e-7);
        await Assert.That(fit.Clearance.Reached).IsFalse();
        await Assert.That(fit.Clearance.Offset).IsEqualTo(1d);

        var replay = Read(root, splits, fit.Levels.ToArray());
        await Assert.That(replay.Evaluator.Controls.SequenceEqual(edited.Controls)).IsTrue();
        await Assert.That(replay.ControlLevels.SequenceEqual(layout.ControlLevels)).IsTrue();
        await Assert.That(replay.Owners.SequenceEqual(layout.Owners)).IsTrue();
    }

    [Test]
    public async Task Should_count_sector_copies_in_the_refined_response_but_publish_only_the_two_leaders_in_pick_order()
    {
        var root = Grid();
        var body = Plate();
        FormFaceRefinement[] splits = [new(0, 2, 2), new(1, 2, 2), new(2, 2, 2), new(3, 2, 2)];
        var layout = Read(root, splits);
        var symmetry = Half(layout);
        var corner = root.Faces[3].C;
        var center = root.Faces[0].C;
        var leader = Land(body, layout.Evaluator.Controls[corner], 0);
        var axial = Land(body, layout.Evaluator.Controls[center], 0);
        FormControlMove[] picks = [new(corner, leader), new(center, axial)];
        var found = Fit(body, root, splits, [], picks, 0, false, symmetry: symmetry);
        await Assert.That(found.Positions.Select(m => m.Index).SequenceEqual([corner, center])).IsTrue();
        var partner = symmetry.Partners[corner];
        await Assert.That(partner).IsEqualTo(0);
        await Assert.That(found.Layout.Evaluator.Controls[partner].Z).IsEqualTo(5d).Within(1e-7);
        await Assert.That(found.Positions[0].Position.OffsetFrom(leader).Length).IsLessThan(1e-7);
        await Assert.That(found.Positions[1].Position.OffsetFrom(axial).Length).IsLessThan(1e-7);
        await Assert.That(found.Levels[0].Details.Select(row => row.Index).SequenceEqual([partner, center, corner])).IsTrue();
        await Assert.That(found.Clearance.Verdict).IsEqualTo(FormPullVerdict.NotMeasured);
        await Assert.That(FormTargetPull.TryFitLevelLandings(body, root, splits, [],
            [picks[0], new(partner, leader)], 0, 1, false, out _, symmetry: symmetry)).IsFalse();
        await Assert.That(FormTargetPull.TryFitLevelLandings(body, root, splits, [], picks,
            0, 1, false, out _, [partner], symmetry)).IsFalse();
        await Assert.That(FormTargetPull.TryFitLevelLandings(body, root, splits, [], picks,
            0, 1, false, out _, [1], symmetry)).IsFalse();
    }

    [Test]
    public async Task Should_refuse_an_invisible_or_unavailable_control_and_report_no_partial_edit()
    {
        var root = Grid();
        var body = Plate();
        FormFaceRefinement[] splits = [new(0, 2, 2)];
        var layout = Read(root, splits);
        var hidden = layout.ControlLevels.IndexOf(-1);
        await Assert.That(hidden).IsGreaterThan(0);
        var first = new FormControlMove(0, new(-4.375, -4.375, 5));
        await Refuse([]);
        await Refuse([first, first]);
        await Refuse([first], [0]);
        await Refuse([first], [hidden]);
        await Refuse([first], [9, 9]);
        await Refuse([new(hidden, new(0, 0, 5))]);
        await Refuse([new(25, default)]);
        await Refuse([new(1, new(0, 0, double.NaN))]);
        await Refuse([first], preview: 5);
        await Refuse([first], offset: double.PositiveInfinity);
        await Assert.That(FormTargetPull.TryFitLevelLandings(body, root, splits, [default], [first], 0, 1, true, out _))
            .IsFalse();
        var sheet = BrepPrimitives.CreateSurfaceSheet(new BSplineSurface(1, 1,
            [new(0, 0, 0), new(0, 10, 0), new(10, 0, 0), new(10, 10, 0)], [0, 0, 1, 1], [0, 0, 1, 1]));
        await Assert.That(FormTargetPull.TryFitLevelLandings(sheet, root, splits, [], [first], -1, 1, false, out _))
            .IsFalse();
        await Assert.That(() => FormTargetPull.TryFitLevelLandings(body, root, splits, [], [first], 0, 1, true, out _,
            cancellationToken: new(true))).Throws<OperationCanceledException>();

        async Task Refuse(FormControlMove[] request, int[]? held = null, int preview = 1, double offset = 0)
        {
            var success = FormTargetPull.TryFitLevelLandings(body, root, splits, [], request, offset, preview, false,
                out var fit, held);
            await Assert.That(success).IsFalse();
            await Assert.That(fit).IsNull();
        }
    }

    [Test]
    public async Task Should_budget_the_actual_evaluator_even_when_the_move_addresses_a_control()
    {
        var cage = Grid(4);
        var body = Plate();
        FormFaceRefinement[] splits = [new(0, 4, 4)];
        var layout = Read(cage, splits);
        var ids = Enumerable.Range(0, layout.ControlLevels.Length).Where(i => layout.ControlLevels[i] >= 0).Take(31).ToArray();
        // 16 coarse quads × 4² evaluator growth × 2 × 4⁴ preview × 31 = 4,063,232.
        await Assert.That(ids.Length).IsEqualTo(31);
        var request = ids.Select(id => new FormControlMove(id, layout.Evaluator.Controls[id] with { Z = 5 })).ToArray();
        await Assert.That(FormTargetPull.TryFitLevelLandings(body, cage, splits, [], request, 0, 4, false, out _)).IsFalse();

        var dense = Grid(16);
        var many = Enumerable.Range(0, 257).Select(id => new FormControlMove(id, new(0, 0, 5))).ToArray();
        await Assert.That(FormTargetPull.TryFitLevelLandings(body, dense, [new(0, 2, 2)], [], many, 0, 0, false, out _)).IsFalse();
    }

    private static FormLevelPullFit Fit(Brep body, FormControlCage3d root, FormFaceRefinement[] splits,
        FormCageLevel[] levels, FormControlMove[] landed, double offset, bool surface,
        ReadOnlySpan<int> frozen = default, FormCircularSymmetry3d? symmetry = null) =>
        FormTargetPull.TryFitLevelLandings(body, root, splits, levels, landed, offset, 1, surface, out var fit,
            frozen, symmetry) ? fit : throw new InvalidOperationException("The refined landing should fit.");

    private static Point3d Land(Brep body, Point3d source, double offset)
    {
        var target = FormTargetPull.PrepareBody(body);
        var start = target.Start(source, offset).Start ?? throw new InvalidOperationException("Missing plate probe.");
        var result = FormTargetPull.Land([start], offset, target.LandingTolerance, target.Measure).Single();
        return result.Point ?? throw new InvalidOperationException("Unable to reach the underside of the plate.");
    }

    private static FormCircularSymmetry3d Half(FormLevelLayout layout)
    {
        var net = layout.Evaluator;
        var cycles = net.Faces.Select(f => new CageQuad(f[0], f[1], f[2], f[3])).ToArray();
        var cage = new FormControlCage3d(net.Controls.AsSpan(), cycles);
        return FormCircularSymmetry3d.TryDerive(cage, default, new(0, 0, 1), 2, out var pair)
            ? pair : throw new InvalidOperationException("Missing half turn.");
    }

    private static FormLevelLayout Read(FormControlCage3d root, FormFaceRefinement[] splits, FormCageLevel[]? levels = null) =>
        root.TryBuildLevelLayout(splits, out var found, levels: levels) ? found : throw new InvalidOperationException("Invalid hierarchy.");

    private static Point3d Limit(CatmullClarkRefinement net, int id) =>
        CatmullClarkSubdivision3d.TryEvaluateLimitVertices(net.Controls.AsSpan(), net.Faces.AsSpan(), out var points,
            net.Creases.AsSpan(), net.CornerSharpness.AsSpan()) ? points[id] : throw new InvalidOperationException("No limit vertices.");

    private static FormControlCage3d Grid(int spans = 2) =>
        FormControlCage3d.TryCreatePrimitive(FormCagePrimitive.Plane, new(new(10, 10, 1), (spans, spans, 1)), out var cage)
            ? cage : throw new InvalidOperationException("The refined sheet should fit.");

    private static Brep Plate() =>
        BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(-20, -20, 5)), 40, 40, 2);
}
