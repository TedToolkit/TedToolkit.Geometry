// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays solidcore-forms/src/form_clearance/tests.rs plate, sheet, shadow and budget controls.

namespace TedToolkit.Geometry.Tests;

internal sealed class FormPullClearanceParityTests
{
    private const double T = .005;
    private static readonly int[] All = Enumerable.Range(0, 16).ToArray();

    [Test]
    [Arguments(.5, true)]
    [Arguments(.49, false)]
    public async Task Should_judge_the_entire_flat_fit_and_report_the_distance_of_a_station_on_the_limit(double z, bool kept)
    {
        var target = Plate();
        var panel = Panel(z);
        var looks = 2000;
        var found = FormTargetPull.CheckClearance(target, panel, All, .5, T, ref looks);
        await Assert.That(found.Answer).IsEqualTo(kept ? FormClearanceAnswer.Kept : FormClearanceAnswer.Broken);
        var least = found.Least ?? throw new InvalidOperationException("The fit needs a measured station.");
        await Assert.That(least.Distance).IsEqualTo(z).Within(1e-9);
        await Assert.That(least.Point.Z).IsEqualTo(z).Within(1e-9);
        await Assert.That(found.Cells > 0 && (!kept || found.Cells <= 64)).IsTrue();
        await Assert.That(looks is >= 1000 and <= 1984).IsTrue();

        // A face whose neighbors can move it still owns just one requested cell.
        var selected = FormTargetPull.CheckClearance(target, panel, [5, 5, 5], .5, T, ref looks);
        await Assert.That(selected.Answer).IsEqualTo(found.Answer);
        if (kept)
            await Assert.That(selected.Cells).IsEqualTo(1);
    }

    [Test]
    [Arguments(-5d, -5d, true)]
    [Arguments(-5d, -5.01, false)]
    [Arguments(-5d, 5d, false)]
    [Arguments(5d, -5d, false)]
    [Arguments(-16d, -5d, false)]
    [Arguments(-.001, -.001, true)]
    [Arguments(.006, 0d, true)]
    [Arguments(0d, 0d, true)]
    [Arguments(-.004, 0d, true)]
    [Arguments(-.006, 0d, false)]
    public async Task Should_decide_signed_depth_and_touch_on_the_original_surface(double z, double offset, bool kept)
    {
        var looks = 4096;
        var found = FormTargetPull.CheckClearance(Plate(), Panel(z), All, offset, T, ref looks);
        await Assert.That(found.Answer).IsEqualTo(kept ? FormClearanceAnswer.Kept : FormClearanceAnswer.Broken);
        var at = found.Least ?? throw new InvalidOperationException("Expected the unshifted witness.");
        await Assert.That(at.Point.Z).IsEqualTo(z).Within(1e-9);
        await Assert.That(at.Distance).IsEqualTo(z < -10 ? -(20 + z) : z).Within(1e-8);
        await Assert.That(looks >= 2048).IsTrue();
    }

    [Test]
    public async Task Should_hold_a_shadow_to_the_side_of_each_disconnected_part_and_only_the_faces_asked_about()
    {
        var above = Panel(5, 40, 2);
        var below = Panel(-10, 40, 2);
        var vertices = above.Controls.ToArray().Concat(below.Controls.ToArray()).ToArray();
        var faces = above.Faces.ToArray().Concat(below.Faces.ToArray().Select(q =>
            new CageQuad(9 + q.A, 9 + q.B, 9 + q.C, 9 + q.D))).ToArray();
        var both = new FormControlCage3d(vertices, faces);
        var looks = 2000;
        var body = Plate();
        var positive = FormTargetPull.CheckClearance(body, both, [0, 1, 2, 3], 2, T, ref looks);
        var negative = FormTargetPull.CheckClearance(body, both, [4, 5, 6, 7], -2, T, ref looks);
        var joined = FormTargetPull.CheckClearance(body, both, [6, 7, 1, 4, 0, 5, 2, 3], 2, T, ref looks);
        await Assert.That(positive.Answer).IsEqualTo(FormClearanceAnswer.Kept);
        await Assert.That(negative.Answer).IsEqualTo(FormClearanceAnswer.Kept);
        await Assert.That(joined.Answer).IsEqualTo(FormClearanceAnswer.Broken);
        await Assert.That(joined.Least?.Distance ?? 0).IsEqualTo(-10d).Within(1e-7);
    }

    [Test]
    public async Task Should_keep_positive_sheet_distance_on_either_side_and_refuse_an_offset_that_needs_material()
    {
        var sheet = BrepPrimitives.CreateSurfaceSheet(new BSplineSurface(1, 1,
            [new(-50, -50, 0), new(-50, 50, 0), new(50, -50, 0), new(50, 50, 0)], [0, 0, 1, 1], [0, 0, 1, 1]));
        foreach (var (z, expected) in new[] { (1d, true), (-1d, true), (.9, false) })
        {
            var looks = 2000;
            var found = FormTargetPull.CheckClearance(sheet, Panel(z, 60), All, 1, T, ref looks);
            await Assert.That(found.Answer).IsEqualTo(expected ? FormClearanceAnswer.Kept : FormClearanceAnswer.Broken);
            await Assert.That(found.Least?.Distance ?? 0).IsEqualTo(Math.Abs(z)).Within(1e-8);
        }

        var left = 20;
        foreach (var offset in new[] { 0d, -1, .004 })
        {
            var answer = FormTargetPull.CheckClearance(sheet, Panel(1), [0], offset, T, ref left);
            await Assert.That(answer.Reason == FormClearanceReason.Sheet).IsTrue();
            await Assert.That(answer.Least).IsNull();
            await Assert.That(answer.Cells).IsEqualTo(0);
        }
        await Assert.That(left).IsEqualTo(20);
    }

    [Test]
    public async Task Should_spend_only_half_of_the_remaining_looks_and_charge_the_cells_before_the_witness_search()
    {
        var looks = 20;
        var panel = Panel(.5);
        var body = Plate();
        foreach (var left in new[] { 10, 5, 3, 2, 1, 1 })
        {
            var found = FormTargetPull.CheckClearance(body, panel, All, .5, T, ref looks);
            await Assert.That(found.Answer).IsEqualTo(FormClearanceAnswer.Unproven);
            await Assert.That(found.Reason == FormClearanceReason.WorkLimit).IsTrue();
            await Assert.That(looks).IsEqualTo(left);
        }
        var last = FormTargetPull.CheckClearance(body, panel, [0], .5, T, ref looks);
        await Assert.That(last.Cells).IsEqualTo(0);
        await Assert.That(last.Least).IsNull();
        await Assert.That(last.Reason == FormClearanceReason.WorkLimit).IsTrue();
    }

    [Test]
    public async Task Should_deduct_control_uncertainty_from_separation_and_from_the_breaking_witness()
    {
        var plate = Plate();
        foreach (var (z, error, expected) in new[]
        {
            (.5, .004, FormClearanceAnswer.Kept),
            (.5, .006, FormClearanceAnswer.Unproven),
            (.494, .002, FormClearanceAnswer.Unproven),
            (.49, .002, FormClearanceAnswer.Broken)
        })
        {
            var looks = 256;
            // Face five is regular. Its sixteen polynomial coefficients are enough
            // for the whole proof, even when the original cage has boundary rings.
            var result = FormTargetPull.CheckClearance(plate, Panel(z), [5], .5, T, ref looks, controlError: error);
            await Assert.That(result.Answer).IsEqualTo(expected);
            await Assert.That(result.Least?.Distance ?? 0).IsEqualTo(z).Within(1e-8);
        }
    }

    [Test]
    public async Task Should_refuse_hostile_requests_before_early_target_answers_and_propagate_cancellation()
    {
        var body = Plate();
        var cage = Panel(1);
        var looks = 100;
        var coarse = FormTargetPull.CheckClearance(body.WithTolerance(.3), cage, All, .5, T, ref looks);
        await Assert.That(coarse.Reason == FormClearanceReason.TargetTolerance).IsTrue();
        var whole = BrepPrimitives.CreateCylinder(Frame3d.Identity, 25, 100);
        var available = 100;
        // Work::new reserves half the looks. The coarse walk checks 25
        // cells and its 12 remaining probes cannot finish a lower() round.
        // The full pass has 13 looks. The nearest root centres are still
        // outside the wall at (±25, ±25, 1). This sample cannot prove a fit.
        var partial = FormTargetPull.CheckClearance(whole, cage, All, .5, T, ref available);
        await Assert.That(partial.Answer).IsEqualTo(FormClearanceAnswer.Unproven);
        await Assert.That(partial.Reason == FormClearanceReason.WorkLimit).IsTrue();
        await Assert.That(available).IsEqualTo(50);
        await Assert.That(partial.Cells).IsEqualTo(38);
        var side = partial.Least ?? throw new InvalidOperationException("Expected a measured side station.");
        await Assert.That(Math.Abs(side.Point.X)).IsEqualTo(25d).Within(1e-9);
        await Assert.That(Math.Abs(side.Point.Y)).IsEqualTo(25d).Within(1e-9);
        await Assert.That(side.Point.Z).IsEqualTo(1d).Within(1e-9);
        await Assert.That(side.Distance).IsEqualTo(25 * (Math.Sqrt(2) - 1)).Within(1e-8);

        // Keep the same body, cage, order and tolerance. Deeper stations
        // reach the disk's interior, one millimetre inside the material.
        var enough = 1000;
        var inside = FormTargetPull.CheckClearance(whole, cage, All, .5, T, ref enough);
        await Assert.That(inside.Answer).IsEqualTo(FormClearanceAnswer.Broken);
        var at = inside.Least ?? throw new InvalidOperationException("The panel crosses the base disk's interior.");
        await Assert.That(at.Point.Z).IsEqualTo(1d).Within(1e-9);
        await Assert.That(at.Distance).IsEqualTo(-1d).Within(1e-8);
        await Assert.That(double.Hypot(at.Point.X, at.Point.Y)).IsLessThan(24d);
        await Assert.That(inside.Cells).IsEqualTo(112);
        await Assert.That(enough).IsEqualTo(792);
        var unsupported = BrepPrimitives.CreateCylinder(Frame3d.Identity, 25, 100, 0, 120);
        var missing = FormTargetPull.CheckClearance(unsupported, cage, All, .5, T, ref looks);
        await Assert.That(missing.Answer).IsEqualTo(FormClearanceAnswer.Unproven);
        await Assert.That(missing.Reason == FormClearanceReason.TargetSurface).IsTrue();
        await Assert.That(() => FormTargetPull.CheckClearance(unsupported, cage, All, .5, T, ref looks,
            [new(new(0, 1), double.NaN)])).Throws<ArgumentException>();
        await Assert.That(() => FormTargetPull.CheckClearance(body, cage, [999], .5, T, ref looks))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => FormTargetPull.CheckClearance(body, cage, All, double.NaN, T, ref looks))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => FormTargetPull.CheckClearance(body, cage, All, .5, 0, ref looks))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => FormTargetPull.CheckClearance(body, cage, All, .5, T, ref looks,
            cancellationToken: new(true))).Throws<OperationCanceledException>();
        await Assert.That(looks).IsEqualTo(100);
    }

    private static Brep Plate()
    {
        if (!Frame3d.TryCreate(new(-150, -150, -20), new(1, 0, 0), new(0, 1, 0), out var frame))
            throw new InvalidOperationException("A valid plate frame is required.");
        return BrepPrimitives.CreateBox(frame, 300, 300, 20);
    }

    private static FormControlCage3d Panel(double z, double width = 200, int spans = 4)
    {
        var points = new List<Point3d>();
        var faces = new List<CageQuad>();
        var row = spans + 1;
        for (var j = 0; j <= spans; j++)
        for (var i = 0; i <= spans; i++)
        {
            var id = points.Count;
            points.Add(new(width * ((double)i / spans - .5), width * ((double)j / spans - .5), z));
            if (i != spans && j != spans)
                faces.Add(new(id, id + 1, id + row + 1, id + row));
        }
        return new(points.ToArray(), faces.ToArray());
    }
}
