// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays cad-geom/src/plate_layout_tests.rs::any_pair_within_checks_every_pair,
// circle_loops_are_one_clockwise_arc_each and feature-frames/src/joint_plate_tests.rs:849..963.

using static TedToolkit.Geometry.JointPlateLayout;

namespace TedToolkit.Geometry.Tests;

internal sealed class JointPlateCircleTests
{
    [Test]
    public async Task Should_detect_an_inclusive_match_between_the_last_two_positions()
    {
        Point2d[] points = [new(0, 0), new(30, 0), new(30, 22)];
        await Assert.That(AnyPairWithin(points, 22)).IsTrue();
        await Assert.That(AnyPairWithin(points, 21.9)).IsFalse();
        await Assert.That(AnyPairWithin(points, Math.BitDecrement(22))).IsFalse();
        await Assert.That(AnyPairWithin([points[0]], 1e9)).IsFalse();
        await Assert.That(AnyPairWithin([], 1)).IsFalse();
        await Assert.That(AnyPairWithin([new(double.NaN, 0), default], 1)).IsFalse();
        await Assert.That(AnyPairWithin([new(double.NaN, 0), .. points], 22)).IsTrue();
        await Assert.That(AnyPairWithin([new(3, 4), default], 5)).IsTrue();
        await Assert.That(AnyPairWithin([points[1], points[1]], 0)).IsTrue();
        await Assert.That(AnyPairWithin([points[1], points[1]], -1)).IsFalse();
        await Assert.That(AnyPairWithin([points[1], points[1]], double.NaN)).IsFalse();
    }

    [Test]
    public async Task Should_create_one_clockwise_turn_per_center_in_input_order()
    {
        Point2d[] centers = [new(1, 2), new(-3, 4)];
        var loops = CreateCircleLoops(centers, 11);
        await Assert.That(loops.Length).IsEqualTo(centers.Length);
        for (var i = 0; i < centers.Length; i++)
        {
            var loop = loops[i];
            await Assert.That(loop.Segments.Length).IsEqualTo(1);
            await Assert.That(loop.Segments[0]).IsEqualTo(new ProfileArc(centers[i], 11, 0, -Math.Tau));
            await Assert.That(loop.GetSignedArea().Value).IsEqualTo(-121 * Math.PI).Within(1e-9);
        }

        var bores = CreateHoleLoops([Hole(centers[0]), Hole(centers[1])], 22);
        await Assert.That(bores.Length).IsEqualTo(2);
        for (var i = 0; i < bores.Length; i++)
            await Assert.That(bores[i].Segments.SequenceEqual(loops[i].Segments)).IsTrue();
        await Assert.That(CreateCircleLoops([], 11).Length).IsEqualTo(0);
        var repeated = CreateCircleLoops([centers[1], centers[1]], 2);
        await Assert.That(repeated.Length).IsEqualTo(2);
        await Assert.That(repeated[0].Segments.SequenceEqual(repeated[1].Segments)).IsTrue();
    }

    [Test]
    public async Task Should_distinguish_a_degenerate_radius_from_a_rejected_hole_diameter_or_center()
    {
        foreach (var radius in new[] { 0d, -1, double.NaN, double.NegativeInfinity, double.PositiveInfinity })
            await Assert.That(CreateCircleLoops([default], radius).Length).IsEqualTo(0);
        await Assert.That(CreateCircleLoops([new(1, 2)], double.Epsilon).Length).IsEqualTo(1);
        // The radius helper copies centres verbatim. The feature validates
        // the diameter and every centre before asking for bore loops.
        var missing = new Point2d(double.NaN, 0);
        var ring = CreateCircleLoops([missing], 11).Single();
        var arc = (ProfileArc)ring.Segments.Single();
        await Assert.That(double.IsNaN(arc.Center.X)).IsTrue();
        await Assert.That(() => CreateHoleLoops([Hole(missing)], 22)).Throws<ArgumentException>();
        await Assert.That(() => CreateHoleLoops([Hole(new(1e7, 0))], 22)).Throws<ArgumentException>();
        await Assert.That(() => CreateHoleLoops([Hole(new(0, -1e7))], 22)).Throws<ArgumentException>();
        await Assert.That(CreateHoleLoops([Hole(new(1e6, -1e6))], 1).Length).IsEqualTo(1);
        foreach (var diameter in new[] { -1d, 0, .5, double.NaN, double.PositiveInfinity, 1e300 })
            await Assert.That(() => CreateHoleLoops([], diameter)).Throws<ArgumentOutOfRangeException>();
    }

    [Test]
    public async Task Should_keep_twelve_ordered_K_joint_bores_and_refuse_collisions_after_placement()
    {
        var t = Math.Sqrt(.5);
        JointPlateMember[] members =
        [
            JointPlateMember.Unmeasured(new(1, 0), 0, 100, 80, true, 0, 260),
            JointPlateMember.Unmeasured(new(t, t), 0, 100, 80, false, 0, 260),
            JointPlateMember.Unmeasured(new(-t, t), 0, 100, 80, false, 0, 260),
        ];
        var boundary = CreateOutline(members).Boundary;
        var pattern = new JointPlateHoleSpec(22, 30, 60, 30);
        var holes = PlaceHoles(members, boundary, pattern);
        await Assert.That(holes.Length).IsEqualTo(12);
        var region = CreatePlateRegion(boundary, holes, 22);
        var packerCuts = CreateHoleLoops(holes, 22);
        await Assert.That(region.Outer).IsEqualTo(boundary);
        await Assert.That(region.Holes.Length).IsEqualTo(12);
        for (var i = 0; i < holes.Length; i++)
        {
            var expected = new ProfileArc(holes[i].Center, 11, 0, -Math.Tau);
            await Assert.That(region.Holes[i].Segments.Single()).IsEqualTo(expected);
            await Assert.That(packerCuts[i].Segments.Single()).IsEqualTo(expected);
        }
        await Assert.That(region.GetSignedArea().Value)
            .IsEqualTo(103792.8066 - 12 * Math.PI * 121).Within(1e-3);
        foreach (var spec in new[] { pattern with { Pitch = 22 }, pattern with { Gauge = 10 } })
        {
            var close = PlaceHoles(members, boundary, spec);
            await Assert.That(close.Length).IsGreaterThan(1);
            await Assert.That(() => CreatePlateRegion(boundary, close, spec.Diameter))
                .Throws<ArgumentException>().WithMessageMatching("*Two holes touch or overlap.*");
        }
    }

    private static JointPlateHole Hole(Point2d center) => new(center, 0, center.X, center.Y);
}
