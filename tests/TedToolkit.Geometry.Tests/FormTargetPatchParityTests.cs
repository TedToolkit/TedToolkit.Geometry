// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Public controls for solidcore-forms/src/form_clearance/target.rs::halves,
// form_limit.rs::patch_bends and distance_bound.rs::quotient_error.

namespace TedToolkit.Geometry.Tests;

internal sealed class FormTargetPatchParityTests
{
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_separate_after_halving_the_weighted_hump_in_either_direction(bool swap)
    {
        var target = BrepPrimitives.CreateSurfaceSheet(Arch(swap));
        // The middle row is at 3 with weight .5. Its actual lift is
        // 3t(1−t)/(1−t(1−t)), peaking at 1. The unsplit hull reaches 3.
        var above = Ask(target, 2, 1);
        var below = Ask(target, -1, 1);
        await Assert.That(above.Answer).IsEqualTo(FormClearanceAnswer.Kept);
        await Assert.That(below.Answer).IsEqualTo(FormClearanceAnswer.Kept);
        var tooClose = Ask(target, 1.98, 1);
        await Assert.That(tooClose.Answer).IsEqualTo(FormClearanceAnswer.Broken);
        var witness = tooClose.Least ?? throw new InvalidOperationException("Expected the center of the panel.");
        await Assert.That(witness.Distance).IsEqualTo(.98).Within(1e-7);
        await Assert.That(Ask(target, 2, -1).Reason == FormClearanceReason.Sheet).IsTrue();
        await Assert.That(Ask(target, 2, 1, 0).Reason == FormClearanceReason.WorkLimit).IsTrue();
    }

    [Test]
    public async Task Should_keep_every_span_and_measure_the_worse_one_in_model_coordinates()
    {
        // The shared control at U=0 is only present after knot insertion.
        // Each outer control row is at 0 and each interior one is at 2.
        var target = BrepPrimitives.CreateSurfaceSheet(new BSplineSurface(2, 1,
            [new(-3, -2, 0), new(-3, 2, 0), new(-1, -2, 2), new(-1, 2, 2),
             new(1, -2, 2), new(1, 2, 2), new(3, -2, 0), new(3, 2, 0)],
            [-3, -3, -3, 0, 3, 3, 3], [4, 4, 5, 5]));
        await Assert.That(Ask(target, 3, 1).Answer).IsEqualTo(FormClearanceAnswer.Kept);
        var missed = Ask(target, 2.98, 1);
        await Assert.That(missed.Answer).IsEqualTo(FormClearanceAnswer.Broken);
        var witness = missed.Least ?? throw new InvalidOperationException("The double control row must be measured.");
        await Assert.That(witness.Distance).IsEqualTo(.98).Within(1e-7);
    }

    [Test]
    public async Task Should_use_the_complete_extracted_chart_rather_than_the_unchanged_source_net()
    {
        // CreateSurfaceSheet extracts a complete support rectangle. Its face
        // retains the authored net for exchange, but its chart ends at U=.25.
        var rectangle = BrepPrimitives.CreateSurfaceSheet(Arch(false), new Bounds2d(0, 0, .25, 1));
        await Assert.That(rectangle.Faces[0].NurbsForm.ActiveSurfaceBounds.Max.X).IsEqualTo(1d);
        await Assert.That(rectangle.Faces[0].Surface.ActiveSurfaceBounds.Max.X).IsEqualTo(.25);
        await Assert.That(Ask(rectangle, 2, 1).Answer).IsEqualTo(FormClearanceAnswer.Kept);
        // The panel at z=1 meets the crest of the full arch. Over [0,.25]
        // the rightmost X is -1/.8125, more than .75 from the entire panel.
        await Assert.That(Ask(rectangle, 1, .75).Answer).IsEqualTo(FormClearanceAnswer.Kept);
        await Assert.That(Ask(BrepPrimitives.CreateSurfaceSheet(Arch(false)), 1, .75).Answer)
            .IsEqualTo(FormClearanceAnswer.Broken);
    }

    [Test]
    public async Task Should_leave_a_trimmed_support_uncertified_without_a_patch_mask()
    {
        var plane = new BSplineSurface(1, 1,
            [new(0, 0, 0), new(0, 10, 0), new(10, 0, 0), new(10, 10, 0)],
            [0, 0, 10, 10], [0, 0, 10, 10]);
        Point3d a = new(1, 1, 0), b = new(9, 1, 0), c = new(3, 8, 0);
        var target = BrepPrimitives.CreateTrimmedSurfaceSheet(plane,
            [[new LineSegment3d(a, b), new LineSegment3d(b, c), new LineSegment3d(c, a)]]);
        await Assert.That(target.GetLoop(target.Faces[0].Loops[0]).TrimCount).IsEqualTo(3);
        var left = 100;
        var answer = FormTargetPull.CheckClearance(target, Panel(2), [0], 1, .005, ref left);
        await Assert.That(answer.Answer).IsEqualTo(FormClearanceAnswer.Unproven);
        await Assert.That(answer.Reason == FormClearanceReason.TargetSurface).IsTrue();
        await Assert.That(answer.Least).IsNull();
        await Assert.That(left).IsEqualTo(100);
    }

    [Test]
    public async Task Should_read_a_signed_full_sphere_station_just_beside_the_collapsed_pole()
    {
        // 2E47 round-witness. At (.05,.05,15) a generic rational search
        // exhausts its subdivision allowance despite a unique radial foot.
        var target = BrepPrimitives.CreateSphere(Frame3d.Identity, 20);
        var cage = Panel(15);
        var controls = cage.Controls.ToArray();
        for (var k = 0; k < controls.Length; k++)
            controls[k] = new(controls[k].X + .05, controls[k].Y + .05, 15);
        var station = new FormControlCage3d(controls, cage.Faces);
        var left = 2048;
        var kept = FormTargetPull.CheckClearance(target, station, [0], -1, .005, ref left);
        await Assert.That(kept.Answer).IsEqualTo(FormClearanceAnswer.Kept);
        var least = kept.Least ?? throw new InvalidOperationException("Expected a signed radial witness.");
        await Assert.That(least.Distance).IsEqualTo(least.Point.OffsetFrom(default).Length - 20).Within(1e-9);
        await Assert.That(least.Distance).IsLessThan(-4.9);
        await Assert.That(left).IsGreaterThanOrEqualTo(1024);
        var wrong = FormTargetPull.CheckClearance(target, station, [0], 1, .005, ref left);
        await Assert.That(wrong.Answer).IsEqualTo(FormClearanceAnswer.Broken);
        var center = Ask(target, 0, -1, 100);
        await Assert.That(center.Answer).IsEqualTo(FormClearanceAnswer.Unproven);
        await Assert.That(center.Least).IsNull();
    }

    private static FormPullClearance Ask(Brep target, double z, double offset, int looks = 4096) =>
        FormTargetPull.CheckClearance(target, Panel(z), [0], offset, .005, ref looks);

    private static FormControlCage3d Panel(double z) => new(
        [new(-.25, -.25, z), new(.25, -.25, z), new(.25, .25, z), new(-.25, .25, z)], [new(0, 1, 2, 3)]);

    private static BSplineSurface Arch(bool swap)
    {
        Point3d[] points = [new(-2, -2, 0), new(-2, 2, 0), new(0, -2, 3), new(0, 2, 3), new(2, -2, 0), new(2, 2, 0)];
        double[] major = [0, 0, 0, 1, 1, 1];
        double[] minor = [0, 0, 1, 1];
        return swap
            ? new(1, 2, [points[0], points[2], points[4], points[1], points[3], points[5]], minor, major, [1, .5, 1, 1, .5, 1])
            : new(2, 1, points, major, minor, [1, 1, .5, .5, 1, 1]);
    }
}
