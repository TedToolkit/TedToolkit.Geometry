// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Native surface/implicit.rs::curve_off_bound, including the refined radial denominator.

namespace TedToolkit.Geometry.Tests;

internal sealed class AnalyticCurveSupportGapParityTests
{
    [Test]
    [Arguments(1e-10, 2e-10)]
    [Arguments(1e-3, 1.0001e-3)]
    public async Task Should_bound_the_native_near_and_far_plane_segments(double offset, double exclusiveUpper)
    {
        var segment = new LineSegment3d(new(0, 0, offset), new(100, 0, offset)).ToBSplineCurve();
        var plane = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        await Assert.That(segment.TryBoundAnalyticSupportGap(plane, out var gap)).IsTrue();
        await Assert.That(gap).IsGreaterThanOrEqualTo(offset);
        await Assert.That(gap).IsLessThan(exclusiveUpper);
        await Assert.That(segment.TryCertifyOnSurfaces(plane, plane, exclusiveUpper)).IsTrue();
    }

    [Test]
    public async Task Should_tighten_the_native_quarter_circle_radial_gap_using_the_second_denominator()
    {
        const double radius = 5;
        const double error = 1e-10;
        var outer = radius + error;
        var w = Math.Sqrt(.5);
        var arc = new BSplineCurve(2, [new(outer, 0, 0), new(outer, outer, 0), new(0, outer, 0)],
            [0, 0, 0, 1, 1, 1], [1, w, 1]);
        var cylinder = new CylinderSurface3d(Frame3d.Identity, radius);
        await Assert.That(arc.TryBoundAnalyticSupportGap(cylinder, out var bound)).IsTrue();
        await Assert.That(bound).IsGreaterThanOrEqualTo(error);
        await Assert.That(bound).IsLessThan(3 * error);
        await Assert.That(arc.TryCertifyOnSurfaces(cylinder, cylinder, 3 * error)).IsTrue();
        await Assert.That(arc.TryBoundAnalyticSupportGap(new SphereSurface3d(Frame3d.Identity, radius), out _)).IsFalse();
    }

    [Test]
    public async Task Should_bound_cone_rulings_away_from_the_apex_and_refuse_nonpositive_weights_or_unbounded_ranges()
    {
        var cone = new ConeSurface3d(Frame3d.Identity, 0, Math.Atan(1));
        var away = new LineSegment3d(new(1.0001, 0, 1), new(2.0001, 0, 2)).ToBSplineCurve();
        await Assert.That(away.TryBoundAnalyticSupportGap(cone, out var bound)).IsTrue();
        await Assert.That(bound).IsGreaterThanOrEqualTo(.0001);
        await Assert.That(bound).IsLessThan(.0003);

        var crossing = new LineSegment3d(new(-1, 0, -1), new(1, 0, 1)).ToBSplineCurve();
        await Assert.That(crossing.TryBoundAnalyticSupportGap(cone, out _)).IsFalse();

        var plane = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        var negative = new HomogeneousBSplineCurve(1,
            [new(default, -1), new(new(-2, 0, 0), -1)], [0, 0, 1, 1]);
        await Assert.That(negative.TryBoundAnalyticSupportGap(plane, out _)).IsFalse();
        await Assert.That(new Line3d(default, new(1, 0, 0)).TryBoundAnalyticSupportGap(plane, out _)).IsFalse();
        await Assert.That(away.TryBoundAnalyticSupportGap(cone, out _, new(.5, .5))).IsFalse();
    }
}
