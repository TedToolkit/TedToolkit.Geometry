// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Exercises the two equations and partial writes of FindSilSingEfo::evaluate_into.

namespace TedToolkit.Geometry.Tests;

internal sealed class SurfaceSilhouetteSingularityTests
{
    private const SilhouetteSingularityEquation Gaussian = SilhouetteSingularityEquation.GaussianCurvature;
    private const SilhouetteSingularityEquation Principal = SilhouetteSingularityEquation.PrincipalDirection;

    [Test]
    public async Task Should_replay_the_native_plane_and_differentiate_a_quadratic_bowl()
    {
        var plane = Plane(1);
        var eye = PlaneProjection3d.Perspective(default, new(0, 0, 1), new(.5, .5, 0));
        await Assert.That(plane.TryEvaluateSilhouetteSingularity(default, new(1, 1), .5, Gaussian, eye,
            out var sample, out var failure)).IsTrue();
        await Assert.That(failure).IsNull();
        await Assert.That(sample).IsEqualTo(new SilhouetteSingularitySample(0, 0, true));

        // P(u,v) = (u,v,u²+v²). Its Gaussian curvature is 4/(1+4u²+4v²)².
        var bowl = Graph(curveInV: true);
        await Assert.That(bowl.TryEvaluateSilhouetteSingularity(new(.1, .2), new(.9, .6), .25, Gaussian, eye,
            out sample, out failure)).IsTrue();
        const double u = .3, v = .3;
        var denominator = 1 + 4 * u * u + 4 * v * v;
        await Assert.That(sample.Value).IsEqualTo(4 / (denominator * denominator)).Within(1e-12);
        var derivative = -64 * (.8 * u + .4 * v) / Math.Pow(denominator, 3);
        await Assert.That(sample.Derivative).IsEqualTo(derivative).Within(1e-5);
        await Assert.That(sample.FoundAnswer).IsFalse();
    }

    [Test]
    public async Task Should_use_the_smaller_signed_component_and_keep_the_first_direction_on_a_tie()
    {
        var plane = Plane(1);
        foreach (var (view, expected) in new (Vector3d, double)[]
        {
            (new(2, -.25, 3), -.25), (new(-1, 1, 2), -1), (new(0, 1, 2), 0), (new(1e-24, 1, 0), 1e-24),
        })
        {
            await Assert.That(plane.TryEvaluateSilhouetteSingularity(new(.25, .5), new(.25, .5), .5, Principal,
                PlaneProjection3d.Parallel(default, view), out var sample, out var failure)).IsTrue();
            await Assert.That(failure).IsNull();
            await Assert.That(sample).IsEqualTo(new SilhouetteSingularitySample(expected, 0, expected == 0));
        }
        // On z=u² the larger curvature direction is (1,0,2u)/sqrt(1+4u²).
        var cylinder = Graph(curveInV: false);
        await Assert.That(cylinder.TryEvaluateSilhouetteSingularity(new(0, .4), new(1, .4), .25, Principal,
            PlaneProjection3d.Parallel(default, new(.1, 2, 0)), out var curved, out _)).IsTrue();
        await Assert.That(curved.Value).IsEqualTo(.1 / Math.Sqrt(1.25)).Within(1e-12);
        await Assert.That(curved.Derivative).IsEqualTo(-.1 / Math.Pow(1.25, 1.5)).Within(1e-7);
    }

    [Test]
    public async Task Should_use_the_left_knot_frame_before_stepping_onto_the_next_span()
    {
        var folded = new BSplineSurface(1, 1, [new(0, 0, 0), new(0, 1, 0), new(.5, 0, 0), new(.5, 1, 0),
            new(1, 0, .5), new(1, 1, .5)], [0, 0, .5, 1, 1], [0, 0, 1, 1]);
        await Assert.That(folded.TryEvaluateSilhouetteSingularity(new(0, .5), new(1, .5), .5, Principal,
            PlaneProjection3d.Parallel(default, new(1, 2, -1)), out var sample, out _)).IsTrue();
        await Assert.That(sample.Value).IsEqualTo(1);
        await Assert.That(sample.Derivative).IsEqualTo(-1e8).Within(1e-6);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_recover_either_short_tangent_and_take_the_explicit_parallel_view(bool swap)
    {
        var plane = new BSplineSurface(1, 1, [default, new(0, 1e4, 0), new(1e-13, 0, 0), new(1e-13, 1e4, 0)],
            [0, 0, 1, 1], [0, 0, 1, 1]);
        var surface = swap ? plane.SwapUV() : plane;
        var view = PlaneProjection3d.Parallel(default, new(0, 0, 1), new(2, -.25, 3));
        await Assert.That(surface.TryEvaluateSilhouetteSingularity(default, new(1, 1), .5, Principal, view,
            out var sample, out var failure)).IsTrue();
        await Assert.That(failure).IsNull();
        await Assert.That(sample.Value).IsEqualTo(-.25).Within(1e-12);
        await Assert.That(surface.TryEvaluateSilhouetteSingularity(default, new(1, 1), .5, Gaussian, view,
            out sample, out failure)).IsTrue();
        await Assert.That(sample).IsEqualTo(new SilhouetteSingularitySample(0, 0, true));
    }

    [Test]
    public async Task Should_retain_first_station_outputs_when_the_second_station_reaches_the_eye()
    {
        var plane = Plane(1000);
        var eye = new Point3d(500 + 1e-5, 350 + 7e-6, 0);
        var projection = PlaneProjection3d.Perspective(default, new(0, 0, 1), eye);
        await Assert.That(plane.TryEvaluateSilhouetteSingularity(default, new(1, .7), .5, Principal, projection,
            out var sample, out var failure)).IsFalse();
        await Assert.That(failure).IsEqualTo(SilhouetteSingularityFailure.PointAtEye);
        await Assert.That(sample.Value).IsEqualTo(-7e-6).Within(1e-12);
        await Assert.That(sample.Derivative).IsEqualTo(0);
        await Assert.That(sample.FoundAnswer).IsFalse();

        var nearEye = PlaneProjection3d.Perspective(default, new(0, 0, 1), new(500, 350, 9e-7));
        await Assert.That(plane.TryEvaluateSilhouetteSingularity(default, new(1, .7), .5, Principal, nearEye,
            out sample, out failure)).IsFalse();
        await Assert.That(failure).IsEqualTo(SilhouetteSingularityFailure.PointAtEye);
        await Assert.That(sample).IsEqualTo(default(SilhouetteSingularitySample));
        var farEye = PlaneProjection3d.Perspective(default, new(0, 0, 1), new(498, 342, -1));
        await Assert.That(plane.TryEvaluateSilhouetteSingularity(default, new(1, .7), .5, Principal, farEye,
            out sample, out failure)).IsTrue();
        await Assert.That(sample.Value).IsEqualTo(2).Within(1e-12);
        await Assert.That(sample.Derivative).IsEqualTo(1000).Within(2e-5);
    }

    [Test]
    public async Task Should_refuse_a_singular_chart_before_the_eye_and_preserve_a_clipped_forward_step()
    {
        var collapsed = new BSplineSurface(1, 1, [default, default, new(1, 0, 0), new(1, 0, 0)],
            [0, 0, 1, 1], [0, 0, 1, 1]);
        await Assert.That(collapsed.TryEvaluateSilhouetteSingularity(default, new(1, 1), .5, Principal,
            default, out var sample, out var failure)).IsFalse();
        await Assert.That(failure).IsEqualTo(SilhouetteSingularityFailure.SingularSurface);
        await Assert.That(sample).IsEqualTo(default(SilhouetteSingularitySample));
        var projection = PlaneProjection3d.Parallel(default, new(-.25, 2, 0));
        await Assert.That(Plane(1).TryEvaluateSilhouetteSingularity(default, new(1, 1), 1, Principal,
            projection, out sample, out failure)).IsFalse();
        await Assert.That(failure).IsEqualTo(SilhouetteSingularityFailure.OutsideActiveDomain);
        await Assert.That(sample).IsEqualTo(new SilhouetteSingularitySample(-.25, 0, false));
    }

    private static BSplineSurface Plane(double size) => new(1, 1,
        [default, new(0, size, 0), new(size, 0, 0), new(size, size, 0)], [0, 0, 1, 1], [0, 0, 1, 1]);

    private static BSplineSurface Graph(bool curveInV)
    {
        var points = new Point3d[9];
        for (var i = 0; i < 3; i++)
        for (var j = 0; j < 3; j++)
            points[3 * i + j] = new(.5 * i, .5 * j, (i == 2 ? 1 : 0) + (curveInV && j == 2 ? 1 : 0));
        return new(2, 2, points, [0, 0, 0, 1, 1, 1], [0, 0, 0, 1, 1, 1]);
    }
}
