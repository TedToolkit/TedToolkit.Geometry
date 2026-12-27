// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-forms/src/form_clearance/tests.rs:212,479 and
// form_clearance/round.rs::a_rounds_reach_is_its_closed_form.

namespace TedToolkit.Geometry.Tests;

internal sealed class FormCurvedClearanceParityTests
{
    private const double T = .005;

    [Test]
    public async Task Should_measure_the_ball_above_the_plate_and_compare_to_both_components()
    {
        var ball = BrepPrimitives.CreateSphere(Frame3d.Identity.Translate(new(0, 0, 60)), 20);
        var plate = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(-150, -150, -20)), 300, 300, 20);
        var body = Brep.Boolean(plate, ball, BrepBooleanOperation.Union);
        await Assert.That(body.Faces.Length).IsEqualTo(7);
        var above = Ask(body, Panel(0, 80.5, 6), 1, 3000);
        await Assert.That(above.Answer).IsEqualTo(FormClearanceAnswer.Broken);
        var at = above.Least ?? throw new InvalidOperationException("The upper target must supply the witness.");
        await Assert.That(at.Distance).IsEqualTo(.5).Within(1e-3);
        await Assert.That(at.Point.Z).IsEqualTo(80.5).Within(1e-9);
        var between = Ask(body, Panel(0, 20, 6), 1, 3000);
        await Assert.That(between.Answer).IsEqualTo(FormClearanceAnswer.Kept);
    }

    [Test]
    public async Task Should_keep_a_limit_quadball_and_break_the_same_fit_just_over_the_dense_spherical_distance()
    {
        if (!FormControlCage3d.TryCreatePrimitive(FormCagePrimitive.Quadball, new(new(50, 50, 50), (3, 3, 3)), out var cage))
            throw new InvalidOperationException("Expected a three-span ball cage.");
        var source = new FormLimitCage(cage, cage.Controls.ToArray(), 0, [], []);
        var least = double.PositiveInfinity;
        for (var face = 0; face < cage.Faces.Length; face++)
            Visit(source.Cell(face), 7);
        await Assert.That(least).IsGreaterThan(1d);
        var body = BrepPrimitives.CreateSphere(Frame3d.Identity, 20);
        await Assert.That(Ask(body, cage, least + T - .003).Answer).IsEqualTo(FormClearanceAnswer.Kept);
        var broken = Ask(body, cage, least + T + .0001);
        await Assert.That(broken.Answer).IsEqualTo(FormClearanceAnswer.Broken);
        var measured = broken.Least ?? throw new InvalidOperationException("A broken fit needs a measured limit point.");
        await Assert.That(measured.Distance).IsEqualTo(measured.Point.OffsetFrom(default).Length - 20).Within(1e-6);

        // Same limit stations as tests.rs::densest, walked one branch at
        // a time so the last unused generation is never materialized.
        void Visit(FormLimitCage.FormLimitCell cell, int remaining)
        {
            least = Math.Min(least, cell.Center().OffsetFrom(default).Length - 20);
            if (remaining > 1)
                foreach (var child in cell.Split(1e-9))
                    Visit(child, remaining - 1);
        }
    }

    [Test]
    public async Task Should_classify_the_solid_side_even_when_the_entire_panel_is_well_separated_from_the_boundary()
    {
        var ball = BrepPrimitives.CreateSphere(Frame3d.Identity, 20);
        var inside = Panel(0, 15, .4);
        var kept = Ask(ball, inside, -1);
        await Assert.That(kept.Answer).IsEqualTo(FormClearanceAnswer.Kept);
        await Assert.That(kept.Least?.Distance ?? 0).IsLessThan(-4.9);
        await Assert.That(Ask(ball, inside, 1).Answer).IsEqualTo(FormClearanceAnswer.Broken);
        await Assert.That(Ask(ball, Panel(0, 25, .4), -1).Answer).IsEqualTo(FormClearanceAnswer.Broken);
    }

    [Test]
    public async Task Should_distinguish_the_support_disk_from_the_actual_ring_and_see_the_open_bore()
    {
        // round.rs uses this ring at (1,2,3). At z=5 the panel above
        // the tube is exactly one unit above its highest parallel.
        var ring = BrepPrimitives.CreateTorus(Frame3d.Identity.Translate(new(1, 2, 3)), 6, 1);
        var rim = Ask(ring, Panel(7, 5, 1, 2), 1);
        await Assert.That(rim.Answer).IsEqualTo(FormClearanceAnswer.Kept);
        await Assert.That(Ask(ring, Panel(7, 4.99, 1, 2), 1).Answer).IsEqualTo(FormClearanceAnswer.Broken);

        // In the middle of the bore a disk cannot separate the hulls.
        // Each positive-weight quadrant lies on the far side of its own chord.
        var hole = Ask(ring, Panel(2, 3, .4, 2), 2);
        await Assert.That(hole.Answer).IsEqualTo(FormClearanceAnswer.Kept);
        await Assert.That(hole.Least?.Distance ?? 0).IsGreaterThan(3d);
        await Assert.That(Ask(ring, Panel(2, 3, .4, 2), -2).Answer).IsEqualTo(FormClearanceAnswer.Broken);
    }

    [Test]
    public async Task Should_preserve_the_budget_when_a_target_lacks_a_complete_supported_round_chart()
    {
        var panel = Panel(0, 21, 6);
        var complete = BrepPrimitives.CreateCylinder(Frame3d.Identity, 25, 100);
        var looks = 3000;
        var inside = FormTargetPull.CheckClearance(complete, panel, [5], 1, T, ref looks);
        await Assert.That(inside.Answer).IsEqualTo(FormClearanceAnswer.Broken);
        var at = inside.Least ?? throw new InvalidOperationException("Expected the full lower end disk.");
        await Assert.That(at.Point.Z).IsEqualTo(21d).Within(1e-9);
        await Assert.That(at.Distance).IsEqualTo(-21d).Within(1e-8);
        await Assert.That(looks < 3000).IsTrue();

        foreach (var body in new[]
        {
            BrepPrimitives.CreateSphere(Frame3d.Identity, 20, 0, 120),
            BrepPrimitives.CreateTorus(Frame3d.Identity, 6, 1, 0, 90),
            BrepPrimitives.CreateCylinder(Frame3d.Identity, 25, 100, 0, 120)
        })
        {
            var left = 3000;
            var answer = FormTargetPull.CheckClearance(body, panel, [5], 1, T, ref left);
            await Assert.That(answer.Answer).IsEqualTo(FormClearanceAnswer.Unproven);
            await Assert.That(answer.Reason == FormClearanceReason.TargetSurface).IsTrue();
            await Assert.That(answer.Least).IsNull();
            await Assert.That(left).IsEqualTo(3000);
        }
        var sphere = BrepPrimitives.CreateSphere(Frame3d.Identity, 20);
        await Assert.That(Ask(sphere, panel, 1, 0).Reason == FormClearanceReason.WorkLimit).IsTrue();
        await Assert.That(Ask(sphere.WithTolerance(.6), panel, 1).Reason == FormClearanceReason.TargetTolerance).IsTrue();
    }

    private static FormPullClearance Ask(Brep target, FormControlCage3d cage, double offset,
        int looks = FormTargetPull.MaximumClearanceLooks) =>
        FormTargetPull.CheckClearance(target, cage, Enumerable.Range(0, cage.Faces.Length).ToArray(), offset, T, ref looks);

    private static FormControlCage3d Panel(double x, double z, double width, double y = 0)
    {
        if (!FormControlCage3d.TryCreatePrimitive(FormCagePrimitive.Plane, new(new(width, width, 1), (4, 4, 1)), out var panel))
            throw new InvalidOperationException("Expected a four-span rectangular net.");
        var points = panel.Controls.ToArray();
        for (var i = 0; i < points.Length; i++)
            points[i] = new(x + points[i].X, y + points[i].Y, z);
        return new(points, panel.Faces);
    }
}
