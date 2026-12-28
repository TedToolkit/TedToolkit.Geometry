// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays nurbs/b_spline_curve/p3.rs::enclosed_bounds_are_lower_bounds.

namespace TedToolkit.Geometry.Tests;

internal sealed class EnclosedRegularityBoundsTests
{
    [Test]
    public async Task Should_bound_the_native_cubics_on_both_the_whole_and_the_cut_domain()
    {
        Point3d[] six = [default, new(10, 4, 0), new(20, -3, 1), new(30, 5, 2), new(40, 0, 0), new(55, 2, -1)];
        BSplineCurve[] curves =
        [
            new(3, [default, new(1, 1, 0), new(2, 1, .5), new(3, 0, 0)], [0, 0, 0, 0, 1, 1, 1, 1]),
            new(3, six, [0, 0, 0, 0, .3, .6, 1, 1, 1, 1]),
            new(3, six, [0, 0, 0, 0, .5, .5, 1, 1, 1, 1]),
        ];
        foreach (var curve in curves)
        {
            foreach (var domain in new ParameterInterval[] { new(0, 1), new(.2, .7) })
            {
                var bounds = curve.ReadEnclosedRegularityBounds(domain, 1e9, 1e9, CancellationToken.None)!.Value;
                await Assert.That(bounds.Speed).IsGreaterThan(0);
                await Assert.That(bounds.Radius).IsGreaterThan(0);

                var speed = double.PositiveInfinity;
                var radius = double.PositiveInfinity;
                for (var i = 0; i <= 2000; i++)
                {
                    var jet = curve.EvaluateJet(domain.Min + domain.Length * i / 2000d);
                    var v = jet.FirstDerivative;
                    speed = Math.Min(speed, v.Length);
                    radius = Math.Min(radius, v.Length * v.Length * v.Length / v.Cross(jet.SecondDerivative).Length);
                }
                await Assert.That(bounds.Speed).IsLessThanOrEqualTo(speed * (1 + 1e-12));
                await Assert.That(bounds.Radius).IsLessThanOrEqualTo(radius * (1 + 1e-12));
            }
            await Assert.That(curve.FindFirstLowSpeed()).IsNull();
            await Assert.That(curve.FindSmallCurvatureRadius()).IsNull();
        }
    }

    [Test]
    public async Task Should_leave_a_cusp_and_a_tight_regular_turn_to_the_existing_searches()
    {
        double[] knots = [0, 0, 0, 0, 1, 1, 1, 1];
        var cusp = new BSplineCurve(3, [default, new(3, 3, 0), new(0, 3, 0), new(3, 0, 0)], knots);
        await Assert.That(cusp.ReadEnclosedRegularityBounds(new(0, 1), 0, 0, CancellationToken.None)).IsNull();
        await Assert.That(cusp.FindFirstLowSpeed()).IsNotNull();

        var tight = FindSmallCurvatureRadiusTests.Curve(0).ElevateDegree(3);
        var issue = tight.FindSmallCurvatureRadius()!.Value;
        await Assert.That(issue.Minimum.Parameter).IsEqualTo(.5).Within(1e-7);
        await Assert.That(issue.Minimum.Radius).IsEqualTo(.0000125).Within(1e-9);
        var bound = tight.ReadEnclosedRegularityBounds(new(0, 1), 0, issue.Tolerance, CancellationToken.None)!.Value;
        await Assert.That(bound.Speed).IsGreaterThan(issue.Tolerance);
        await Assert.That(bound.Radius).IsLessThan(issue.Tolerance);
    }

    [Test]
    public async Task Should_clear_both_checks_on_a_degree_six_rational_ring_with_193_controls()
    {
        var ring = new Circle3d(Frame3d.Identity, 1.5).ToBSplineCurve();
        var start = ring.DomainStart;
        var step = (ring.DomainEnd - start) / 32;
        for (var i = 1; i < 32; i++)
        {
            if (i % 8 == 0)
                continue;
            ring = ring.InsertKnot(start + i * step, 2);
        }
        ring = ring.ElevateDegree(6);
        var count = ring.ControlPoints.Length;
        await Assert.That(count).IsEqualTo(193);
        var bound = ring.ReadEnclosedRegularityBounds(new(ring.DomainStart, ring.DomainEnd), .001, .001,
            CancellationToken.None)!.Value;
        await Assert.That(bound.Speed).IsGreaterThan(.001);
        await Assert.That(bound.Radius).IsGreaterThan(.001);
        await Assert.That(bound.Radius).IsLessThanOrEqualTo(1.5 + 1e-12);
        await Assert.That(ring.FindFirstLowSpeed()).IsNull();
        await Assert.That(ring.FindSmallCurvatureRadius()).IsNull();
    }

    [Test]
    public async Task Should_decline_the_native_degree_ceiling_and_observe_cancellation()
    {
        var line = new BSplineCurve(1, [default, new(1, 0, 0)], [0, 0, 1, 1]);
        var high = line.ElevateDegree(32);
        await Assert.That(high.ReadEnclosedRegularityBounds(new(0, 1), 0, 0, CancellationToken.None)).IsNull();
        var regular = line.ElevateDegree(3);
        await Assert.That(() => regular.ReadEnclosedRegularityBounds(new(0, 1), 0, 0, new CancellationToken(true)))
            .Throws<OperationCanceledException>();
    }
}
