// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// SolidCore surface/surf_of_revolution/p3.rs::far_side_drop. The line profile
// (4v - 2, 0, 2v - 1) gives the mirrored foot and the clipped edge in closed form.

namespace TedToolkit.Geometry.Tests;

internal sealed class RevolutionFarSideDropParityTests
{
    [Test]
    public async Task Should_apply_the_profile_interval_before_accepting_a_far_side_drop()
    {
        var surface = SignedLine(Frame3d.Identity);
        var target = new Point3d(1.5, 0, -.75);
        var clipped = new Bounds2d(0, .25, 360, .9);
        var nearest = surface.SolveStepPoint(target, new(SurfacePointQuery.Closest, 1e-10, SingleResult: true), clipped).Single();
        await Assert.That(nearest.Parameters.Min.X).IsEqualTo(180d).Within(1e-9);
        await Assert.That(nearest.Parameters.Min.Y).IsEqualTo(.25).Within(1e-9);
        await Assert.That(nearest.Distance).IsEqualTo(double.Hypot(.5, .25)).Within(1e-9);
        var contacts = surface.SolveStepPoint(target, new(SurfacePointQuery.Intersect, 1e-9), clipped);
        await Assert.That(contacts.Length).IsEqualTo(0);
        var refused = surface.SolveStepPoint(target,
            new(SurfacePointQuery.Closest, 1e-10, SingleResult: true, DistanceLimit: .5), clipped);
        await Assert.That(refused.Length).IsEqualTo(0);
    }

    [Test]
    public async Task Should_keep_both_stations_on_the_negative_part_of_a_folded_profile_in_query_order()
    {
        var profile = new BSplineCurve(1, [new(-1, 0, 0), new(-2, 0, 0), new(-1, 0, 0)],
            [0, 0, .5, 1, 1]);
        var surface = new SurfaceOfRevolution3d(Frame3d.Identity, profile);
        var target = new Point3d(1.5, 0, 0);
        var contacts = surface.SolveStepPoint(target, new(SurfacePointQuery.Intersect, 1e-9));
        await Assert.That(contacts.Length).IsEqualTo(2);
        for (var i = 0; i < contacts.Length; i++)
        {
            var foot = contacts[i];
            await Assert.That(foot.Parameters.Min.X).IsEqualTo(180d).Within(1e-9);
            await Assert.That(foot.Parameters.Min.Y).IsEqualTo(.25 + .5 * i).Within(1e-9);
            await Assert.That(foot.Point.OffsetFrom(target).Length).IsLessThan(1e-9);
            await Assert.That(foot.IsRange).IsFalse();
        }
        var one = surface.SolveStepPoint(target, new(SurfacePointQuery.Intersect, 1e-9, SingleResult: true));
        await Assert.That(one.Single()).IsEqualTo(contacts[0]);
    }

    [Test]
    public async Task Should_use_the_placed_axis_and_keep_the_opposite_angle_in_the_requested_window()
    {
        var frame = Frame3d.FromPlane(new(1, 0, 0), 0).Translate(new(13, -4, 2));
        var surface = SignedLine(frame).WithStepDomain(new(135, 0, 450, 1));
        var target = frame.ToWorld(new Point3d(1.5, 0, -.75));
        var options = new SurfacePointSearchOptions(SurfacePointQuery.Closest, 1e-9, SingleResult: true);
        var far = surface.SolveStepPoint(target, options).Single();
        await Assert.That(far.Parameters.Min.X).IsEqualTo(180d).Within(1e-9);
        await Assert.That(far.Parameters.Min.Y).IsEqualTo(.125).Within(1e-9);
        await Assert.That(far.Distance).IsLessThan(1e-9);

        var edge = surface.SolveStepPoint(target, options, new(360, 0, 405, 1)).Single();
        await Assert.That(edge.Parameters.Min.X).IsEqualTo(360d).Within(1e-8);
        await Assert.That(edge.Parameters.Min.Y).IsEqualTo(.725).Within(1e-9);
        await Assert.That(edge.Distance).IsEqualTo(double.Hypot(.6, 1.2)).Within(1e-8);
    }

    [Test]
    public async Task Should_place_a_shallow_negative_witness_even_when_the_mirrored_pass_declines_it()
    {
        const double zone = 1d / 1024;
        var profile = new BSplineCurve(1, [new(-zone, 0, -1), new(-zone, 0, 1)], [0, 0, 1, 1]);
        var surface = new SurfaceOfRevolution3d(Frame3d.Identity, profile);
        // The whole hull lies exactly at -tolerance. The rectangular solve still
        // sees the nearest point of the thin cylinder after the mirrored refusal.
        var target = new Point3d(2 * zone, 0, 0);
        var hit = surface.SolveStepPoint(target, new(SurfacePointQuery.Closest, zone, SingleResult: true)).Single();
        await Assert.That(hit.Distance).IsEqualTo(zone).Within(1e-9);
        await Assert.That(hit.Point.OffsetFrom(new(zone, 0, 0)).Length).IsLessThan(1e-9);
    }

    [Test]
    public async Task Should_keep_the_true_swing_of_a_generator_offset_from_the_start_plane()
    {
        const double height = 1e9;
        const double skew = 2e-6;
        var frame = Frame3d.Identity.Translate(new(0, 0, height));
        var profile = new BSplineCurve(1, [new(-1.5, skew, height - 1), new(-1.5, skew, height + 1)], [0, 0, 1, 1]);
        var surface = new SurfaceOfRevolution3d(frame, profile);
        var target = new Point3d(1.5, 0, height);
        var nearest = surface.SolveStepPoint(target, new(SurfacePointQuery.Closest, 1e-10, SingleResult: true)).Single();
        var expected = 180 + Math.Atan2(skew, 1.5) * 180 / Math.PI;
        await Assert.That(nearest.Parameters.Min.X).IsEqualTo(expected).Within(1e-6);
        await Assert.That(nearest.Distance).IsLessThan(5e-7);
    }

    private static SurfaceOfRevolution3d SignedLine(Frame3d frame) => new(frame, new BSplineCurve(1,
        [frame.ToWorld(new Point3d(-2, 0, -1)), frame.ToWorld(new Point3d(2, 0, 1))], [0, 0, 1, 1]));
}
