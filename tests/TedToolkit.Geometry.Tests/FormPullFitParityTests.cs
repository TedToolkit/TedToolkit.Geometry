// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays engine/src/cmd/forms_prototype/pull.rs::tests at the boundary after landing.

namespace TedToolkit.Geometry.Tests;

internal sealed class FormPullFitParityTests
{
    [Test]
    public async Task Should_verify_the_four_flat_landings_and_account_for_the_rest_of_the_box_separately()
    {
        var plate = Box(new(-200, -200, -171), 400, 400, 20);
        var box = Cage(FormCagePrimitive.Box, 300, 8);
        var picked = new List<FormControlMove>();
        for (var i = 0; i < box.Controls.Length; i++)
        {
            var p = box.Controls[i];
            if (Math.Abs(p.Z + 150) < 1e-6 && p.X is >= -1 and < 38.5 && p.Y is >= -1 and < 38.5)
                picked.Add(new(i, p));
        }
        await Assert.That(picked.Count).IsEqualTo(4);
        var found = Fit(plate, box, [.. picked], 1, 1);
        await Assert.That(found.Affected?.Answer == FormClearanceAnswer.Kept).IsTrue();
        await Assert.That(found.Rest?.Answer == FormClearanceAnswer.Kept).IsTrue();
        await Assert.That(found.Region.Length).IsEqualTo(25);
        var witness = found.Affected?.Least ?? throw new InvalidOperationException("Expected support on the flat face.");
        await Assert.That(witness.Distance).IsEqualTo(1d).Within(1e-6);
        await Assert.That(found.Raised).IsEqualTo(0);
        await Assert.That(found.Rounds).IsEqualTo(0);
        await Assert.That(found.Looks is >= 1 and < 10_000).IsTrue();
        await Assert.That(found.Cage.Controls.SequenceEqual(box.Controls)).IsTrue();
        foreach (var p in found.Positions)
            await Assert.That(p.Position.Z).IsEqualTo(-150d).Within(1e-8);
        await CheckLooks(plate, found, 1);

        var panel = Grid(0, 280, 4);
        var target = Box(new(-300, -300, -25), 600, 600, 20);
        var all = Fit(target, panel, Anchors(panel, -4.5), .5, 1);
        await Assert.That(all.Affected?.Answer == FormClearanceAnswer.Kept).IsTrue();
        await Assert.That(all.Rest).IsNull();
        await Assert.That(all.Positions.All(p => Math.Abs(p.Position.Z + 4.5) < 1e-8)).IsTrue();
        await Assert.That(all.Region.Length).IsEqualTo(panel.Faces.Length);
        await Assert.That(panel.Controls[0].Z).IsEqualTo(0d);
    }

    [Test]
    public async Task Should_leave_the_single_fitted_corner_at_the_requested_offset_when_its_neighbours_cannot_clear()
    {
        // An 18 mm Form sits inside a 20 mm box. Landing its corner on the
        // outward diagonal still leaves the opposite end of its support inside.
        var target = Box(new(-10, -10, -10), 20, 20, 20);
        var cage = Cage(FormCagePrimitive.Box, 18, 8);
        var axis = 1 / Math.Sqrt(3);
        FormControlMove[] corner = [new(0, new(-10 - axis, -10 - axis, 10 + axis))];
        var kept = Fit(target, cage, corner, 1, 2);
        await Assert.That(kept.Affected?.Answer == FormClearanceAnswer.Broken).IsTrue();
        await Assert.That(kept.Rounds).IsGreaterThan(0);
        await Assert.That(kept.Raised).IsEqualTo(0);
        await Assert.That(kept.Positions[0].Position.OffsetFrom(corner[0].Position).Length).IsLessThan(1e-6);
        await Assert.That(kept.Cage.Controls[0]).IsNotEqualTo(corner[0].Position);
        await Assert.That(kept.Cage.Controls[1..].SequenceEqual(cage.Controls[1..])).IsTrue();
        await Assert.That(cage.Controls[0]).IsEqualTo(new Point3d(-9, -9, 9));
    }

    [Test]
    public async Task Should_verify_the_actual_trial_and_report_the_same_low_plate_when_correction_is_off()
    {
        // The flat-panel deficit from form_clearance/raise.rs is supplied at the
        // fit boundary to exercise a correction independent of the initial walk.
        var target = Box(new(-50, -50, -20), 100, 100, 20);
        var original = Grid(2, 40, 4);
        var low = Anchors(original, .7);
        var first = Fit(target, original, low, 1, null, correct: false);
        await Assert.That(first.Affected?.Answer == FormClearanceAnswer.Broken).IsTrue();
        await Assert.That(first.Rounds).IsEqualTo(0);
        await Assert.That(first.Tried).IsNull();
        await CheckLooks(target, first, 1);
        var next = Fit(target, original, low, 1, null);
        await Assert.That(next.Affected?.Answer == FormClearanceAnswer.Kept).IsTrue();
        await Assert.That(next.Rounds).IsGreaterThan(0);
        await Assert.That(next.Looks).IsGreaterThan(first.Looks);
        await Assert.That(next.Raised).IsEqualTo(25);
        await Assert.That(next.LargestRaise is >= .2 and < .45).IsTrue();
        await Assert.That(next.Tried).IsNull();
        await Assert.That(next.Cage.Controls[0].Z).IsGreaterThan(.7);
        await Assert.That(next.Positions.All(p => next.Cage.Controls[p.Index] == p.Position)).IsTrue();
        await Assert.That(original.Controls[0].Z).IsEqualTo(2d);
    }

    [Test]
    public async Task Should_account_for_a_distant_station_that_follows_its_half_turn_leader()
    {
        // Counterpart of a_partner_that_runs_into_the_target_is_seen. The right
        // corner sits one mm above the slope; the rotated copy intersects it.
        var sheet = BrepPrimitives.CreateSurfaceSheet(new BSplineSurface(1, 1,
            [new(-50, -50, 5), new(-50, 50, 5), new(50, -50, -5), new(50, 50, -5)],
            [0, 0, 1, 1], [0, 0, 1, 1]));
        var panel = Grid(5, 40, 8);
        if (!FormCircularSymmetry3d.TryDerive(panel, default, new(0, 0, 1), 2, out var half))
            throw new InvalidOperationException("Expected a half-turn.");
        int last = panel.Controls.Length - 1;
        var z = Math.Sqrt(1.01) - 2;
        FormControlMove[] pick = [new(last, new(20, 20, z))];
        var solo = Fit(sheet, panel, pick, 1, null, correct: false);
        var pair = Fit(sheet, panel, pick, 1, null, correct: false, symmetry: half);
        await Assert.That(solo.Region.SequenceEqual([54, 55, 62, 63])).IsTrue();
        await Assert.That(pair.Region.SequenceEqual([0, 1, 8, 9, 54, 55, 62, 63])).IsTrue();
        await Assert.That(pair.Affected?.Answer == FormClearanceAnswer.Broken).IsTrue();
        var witness = pair.Affected?.Least ?? throw new InvalidOperationException("Expected a witness by the partner.");
        await Assert.That(witness.Point.X).IsLessThan(-10d);
        await Assert.That(pair.Cage.Controls[0].Z).IsEqualTo(z).Within(1e-12);
        await Assert.That(solo.Cage.Controls[0].Z).IsEqualTo(5d);
        await Assert.That(pair.Positions.Length).IsEqualTo(1);
        await Assert.That(pair.Positions[0].Index).IsEqualTo(last);
        await Assert.That(FormTargetPull.TryFitLandings(sheet, panel, [pick[0], new(0, panel.Controls[0])], 1, null,
            out _, symmetry: half)).IsFalse();
    }

    [Test]
    public async Task Should_drop_the_entire_trial_when_a_grazing_lift_crosses_a_folded_sheet()
    {
        // The points see the floor, but their correction rays veer through
        // the upturned wall at x=2. Measurement beyond it can look sufficient.
        var sheet = BrepPrimitives.CreateSplineSheetGrid(new BSplineSurface(1, 1,
            [new(-10, -5, 0), new(-10, 5, 0), new(2, -5, 0), new(2, 5, 0), new(2, -5, 3), new(2, 5, 3)],
            [0, 0, 1, 2, 2], [0, 0, 1, 1]), [1], []);
        var panel = Grid(.7, .4, 4);
        var low = Anchors(panel, .7);
        var lines = Enumerable.Repeat<Vector3d?>(new Vector3d(12, 0, 1), low.Length).ToArray();
        var found = Fit(sheet, panel, low, 1, null, lines);
        await Assert.That(found.Rounds).IsGreaterThan(0);
        await Assert.That(found.Affected?.Answer == FormClearanceAnswer.Broken).IsTrue();
        var tried = found.Tried ?? throw new InvalidOperationException("An intervening wall must stop the trial.");
        await Assert.That(tried.LargestRaise).IsGreaterThan(.2);
        await Assert.That(tried.Least).IsNull();
        await Assert.That(found.Raised).IsEqualTo(0);
        await Assert.That(found.Cage.Controls.SequenceEqual(panel.Controls)).IsTrue();
    }

    [Test]
    public async Task Should_refuse_an_invalid_fit_without_editing_the_source_or_consuming_a_cancelled_trial()
    {
        var body = Box(new(-10, -10, -10), 20, 20, 20);
        var net = Grid(0, 40, 4);
        var move = new FormControlMove(0, new(0, 0, 11));
        await Refuse([], 0);
        await Refuse([move, move], 0);
        await Refuse([new(-1, default)], null);
        await Refuse([new(25, default)], 0);
        await Refuse([new(1, new(double.PositiveInfinity, 0, 0))], 1);
        await Refuse([move], 5);
        await Refuse([move], 1, [default, default]);
        await Refuse([move], 1, [new Vector3d()]);
        await Refuse([move], null, gap: 1001);
        var large = Grid(0, 40, 16);
        await Assert.That(FormTargetPull.TryFitLandings(body, large, Anchors(large, 0), 1, 0, out _)).IsFalse();
        await Assert.That(FormTargetPull.TryFitLandings(body, large, [move], 1, 4, out _)).IsFalse();
        await Assert.That(() => FormTargetPull.TryFitLandings(body, net, [move], 1, 1, out _, cancellationToken: new(true)))
            .Throws<OperationCanceledException>();

        async Task Refuse(FormControlMove[] wanted, int? levels, Vector3d?[]? directions = null, double gap = 1)
        {
            var ok = FormTargetPull.TryFitLandings(body, net, wanted, gap, levels, out var refused, directions);
            await Assert.That(ok).IsFalse();
            await Assert.That(refused).IsNull();
        }
    }

    private static async Task CheckLooks(Brep target, FormPullFit fit, double offset)
    {
        var left = FormTargetPull.MaximumClearanceLooks;
        var first = FormTargetPull.CheckClearance(target, fit.Cage, fit.Region.AsSpan(), offset, .005, ref left);
        await Assert.That(fit.Affected == first).IsTrue();
        var remaining = Enumerable.Range(0, fit.Cage.Faces.Length).Except(fit.Region).ToArray();
        if (remaining.Length != 0)
        {
            var second = FormTargetPull.CheckClearance(target, fit.Cage, remaining, offset, .005, ref left);
            await Assert.That(fit.Rest == second).IsTrue();
        }
        await Assert.That(fit.Looks).IsEqualTo(FormTargetPull.MaximumClearanceLooks - left);
    }

    private static FormPullFit Fit(Brep body, FormControlCage3d input, FormControlMove[] landings, double offset,
        int? levels, Vector3d?[]? lines = null, bool correct = true, FormCircularSymmetry3d? symmetry = null)
    {
        return FormTargetPull.TryFitLandings(body, input, landings, offset, levels, out var fit, lines, correct, symmetry)
            ? fit : throw new InvalidOperationException("Expected a cage edit.");
    }

    private static FormControlCage3d Cage(FormCagePrimitive kind, double size, int spans) =>
        FormControlCage3d.TryCreatePrimitive(kind, new(new(size, size, size), (spans, spans, spans)), out var cage)
            ? cage : throw new InvalidOperationException("Expected the authored cage.");

    private static FormControlCage3d Grid(double z, double size, int spans)
    {
        var cage = Cage(FormCagePrimitive.Plane, size, spans);
        var points = cage.Controls.ToArray();
        for (var i = 0; i < points.Length; i++)
            points[i] = points[i] with { Z = z };
        return new(points, cage.Faces);
    }

    private static FormControlMove[] Anchors(FormControlCage3d cage, double z)
    {
        var moves = new FormControlMove[cage.Controls.Length];
        for (var i = 0; i < moves.Length; i++)
            moves[i] = new(i, cage.Controls[i] with { Z = z });
        return moves;
    }

    private static Brep Box(Point3d corner, double x, double y, double z) =>
        BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(corner.X, corner.Y, corner.Z)), x, y, z);
}
