// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the exact-target branches of engine/src/cmd/forms_prototype/pull.rs.

namespace TedToolkit.Geometry.Tests;

internal sealed class FormBodyPullParityTests
{
    private static readonly Vector3d Up = new(0, 0, 1);
    private static readonly BrepFaceId Top = new(1);

    [Test]
    public async Task Should_classify_the_three_sides_of_a_ball_and_follow_its_outward_normal()
    {
        var target = FormTargetPull.PrepareBody(BrepPrimitives.CreateSphere(Frame3d.Identity, 5));
        var surface = new Point3d(0, 3, 4);
        Point3d[] points = [new(0, 1.5, 2), surface, new(0, 6, 8)];
        var probes = target.Measure(points);
        await Assert.That(target.IsSheet).IsFalse();
        double[] expected = [-2.5, 0, 5];
        for (var i = 0; i < points.Length; i++)
        {
            var probe = probes[i] ?? throw new InvalidOperationException("Expected a sphere measurement.");
            var sample = FormTargetPull.SignedDistance(points[i], probe)
                ?? throw new InvalidOperationException("Expected a signed distance.");
            await Assert.That(probe.Foot.OffsetFrom(surface).Length).IsLessThan(1e-6);
            await Assert.That(sample.Value).IsEqualTo(expected[i]).Within(1e-6);
            await Assert.That(sample.Gradient.Dot(new(0, .6, .8))).IsEqualTo(1d).Within(1e-7);
        }

        var outward = target.Start(surface, 1);
        var landed = Land(target, outward, 1);
        await Assert.That(landed.OffsetFrom(new(0, 3.6, 4.8)).Length).IsLessThan(2e-5);
    }

    [Test]
    public async Task Should_use_the_picked_foot_but_measure_the_whole_slab_and_check_every_wall()
    {
        var target = FormTargetPull.PrepareBody(Box(), [Top]);
        var source = new Point3d(5, 5, -2);
        var nearest = target.Start(source, 1);
        // The source is outside. Just below the picked upper face the same segment is in material.
        await Assert.That(nearest.Face == Top).IsTrue();
        await Assert.That(nearest.Foot?.Z ?? -1).IsEqualTo(10d).Within(1e-8);
        await Assert.That(Land(target, nearest, 1).Z).IsEqualTo(11d).Within(1e-8);

        var batch = target.Measure([source, new(5, 5, .25), new(5, 5, 0), new(0, 0, 0)]);
        await Assert.That(batch[0]?.Side == FormTargetSide.Outside).IsTrue();
        await Assert.That(batch[1]?.Side == FormTargetSide.Inside).IsTrue();
        await Assert.That(batch[2]?.Side == FormTargetSide.On).IsTrue();
        await Assert.That(batch[3]?.Side == FormTargetSide.On).IsTrue();
        foreach (var probe in batch)
            await Assert.That(probe?.Foot.Z ?? -1).IsEqualTo(0d).Within(1e-8);
        // At a shared vertex the first containing face in body order is the bottom.
        await Assert.That(batch[3]?.Normal?.Z ?? 0).IsEqualTo(-1d).Within(1e-9);
        await Assert.That(target.Crosses(source, new(5, 5, 1))).IsTrue();
        await Assert.That(target.Crosses(source, new(5, 5, 0))).IsFalse();
        await Assert.That(target.Crosses(new(5, 5, 0), new(5, 5, 1))).IsFalse();
    }

    [Test]
    public async Task Should_cast_both_rays_and_keep_the_forward_hit_on_a_tie_without_seeing_through_a_face()
    {
        var box = Box();
        var both = FormTargetPull.PrepareBody(box);
        var center = new Point3d(5, 5, 5);
        var positive = both.Start(center, 1, Up);
        var negative = both.Start(center, -1, Up.Scale(-1));
        await Assert.That(positive.Face == Top).IsTrue();
        await Assert.That(negative.Face == new BrepFaceId(0)).IsTrue();
        await Assert.That(Land(both, positive, 1).Z).IsEqualTo(11d).Within(2e-5);
        await Assert.That(Land(both, negative, -1).Z).IsEqualTo(1d).Within(2e-5);

        var top = FormTargetPull.PrepareBody(box, [Top]);
        var hidden = top.Start(new(5, 5, -1), 0, Up);
        await Assert.That(hidden.Status).IsEqualTo(FormBodyPullStatus.Occluded);
        await Assert.That(hidden.Start).IsNull();
        await Assert.That(hidden.Foot).IsNull();
        // The reverse ray can still supply a picked meeting behind the original point.
        var back = top.Start(new(5, 5, 2), 0, Up.Scale(-1));
        await Assert.That(back.Foot?.Z ?? 0).IsEqualTo(10d).Within(1e-9);
        await Assert.That(back.Start?.Direction == Up.Scale(-1)).IsTrue();
        await Assert.That(top.Start(new(12, 5, 5), 1, Up).Status).IsEqualTo(FormBodyPullStatus.NoCrossing);
    }

    [Test]
    public async Task Should_land_on_a_finite_sheet_at_grazing_incidence_and_keep_both_sides_unsigned()
    {
        var target = FormTargetPull.PrepareBody(Plane());
        await Assert.That(target.IsSheet).IsTrue();
        var probes = target.Measure([new(4, 4, -1), new(4, 4, 1), new(4, 4, 0)]);
        await Assert.That(probes[0]?.Side == FormTargetSide.Outside).IsTrue();
        await Assert.That(probes[1]?.Side == FormTargetSide.Outside).IsTrue();
        await Assert.That(probes[2]?.Side == FormTargetSide.On).IsTrue();
        await Assert.That(probes[2]?.Normal?.Z ?? 0).IsEqualTo(1d).Within(1e-9);
        await Assert.That(Land(target, target.Start(new(4, 4, -1), 2), 2).Z).IsEqualTo(-2d).Within(2e-5);
        await Assert.That(Land(target, target.Start(new(4, 4, 0), 2), 2).Z).IsEqualTo(2d).Within(2e-5);
        await Assert.That(target.Crosses(new(4, 4, -1), new(4, 4, 2))).IsTrue();

        // The line z=.001(x−3) hits the finite patch at x=3. The positive station lies at x=5.
        var grazing = target.Start(new(4, 4, .001), .002, new(1, 0, .001));
        await Assert.That(grazing.Foot?.X ?? -1).IsEqualTo(3d).Within(1e-5);
        var station = Land(target, grazing, .002);
        await Assert.That(station.X).IsEqualTo(5d).Within(.011);
        await Assert.That(station.Z).IsEqualTo(.002).Within(target.LandingTolerance);
        await Assert.That(() => target.Start(default, -1)).Throws<ArgumentOutOfRangeException>();
    }

    [Test]
    public async Task Should_refuse_bad_selections_and_preserve_slots_for_unmeasured_points()
    {
        var body = Box();
        await Assert.That(() => FormTargetPull.PrepareBody(body, [])).Throws<ArgumentException>();
        await Assert.That(() => FormTargetPull.PrepareBody(body, [Top, Top])).Throws<ArgumentException>();
        await Assert.That(() => FormTargetPull.PrepareBody(body, [new(6)])).Throws<ArgumentException>();

        var target = FormTargetPull.PrepareBody(body);
        var missing = new Point3d(double.NaN, 0, 0);
        var slots = target.Measure([new(5, 5, 12), missing, new(5, 5, 9)]);
        await Assert.That(slots.Length).IsEqualTo(3);
        await Assert.That(slots[0]?.Side == FormTargetSide.Outside).IsTrue();
        await Assert.That(slots[1]).IsNull();
        await Assert.That(slots[2]?.Side == FormTargetSide.Inside).IsTrue();
        var refusal = target.Start(missing, 1);
        await Assert.That(refusal.Status).IsEqualTo(FormBodyPullStatus.Unmeasured);
        await Assert.That(refusal.Start).IsNull();
        await Assert.That(target.Start(default, 1, default(Vector3d)).Status).IsEqualTo(FormBodyPullStatus.NoDirection);
        await Assert.That(() => target.Start(default, 0, cancellationToken: new(true))).Throws<OperationCanceledException>();
    }

    private static Brep Box() => BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 10);

    private static Brep Plane() => BrepPrimitives.CreateSurfaceSheet(new BSplineSurface(1, 1,
        [new(0, 0, 0), new(0, 10, 0), new(10, 0, 0), new(10, 10, 0)], [0, 0, 1, 1], [0, 0, 1, 1]));

    private static Point3d Land(FormBodyPullTarget body, FormBodyPullStart first, double offset)
    {
        var start = first.Start ?? throw new InvalidOperationException($"The control did not start ({first.Status}).");
        var result = FormTargetPull.Land([start], offset, body.LandingTolerance, body.Measure).Single();
        return result.Point ?? throw new InvalidOperationException($"The walk did not land ({result.Status}).");
    }
}
