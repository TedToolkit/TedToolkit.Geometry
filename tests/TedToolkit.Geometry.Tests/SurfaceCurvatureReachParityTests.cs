// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays surface/extend/tests.rs::curvature_is_curvature_continuous_across_interior_knots,
// a_circle_continues_on_itself_and_mirrors_tangent_and_curvature_continuous, and the
// single quadratic span for which Local::mirrored replaces the second reflected control.

namespace TedToolkit.Geometry.Tests;

internal sealed class SurfaceCurvatureReachParityTests
{
    private const SurfaceBoundarySides High = SurfaceBoundarySides.MaximumU;
    private const CertifiedSurfaceContinuation Curvature = CertifiedSurfaceContinuation.Curvature;
    private static readonly double[] Along = [0, 0, 0, 1, 1, 1];
    private static readonly double[] Across = [0, 0, 1, 1];

    [Test]
    [Arguments(0d)]
    [Arguments(1e-180)]
    [Arguments(.01)]
    public async Task Should_continue_a_quadratic_even_when_a_squared_leg_rounds_to_zero(double leg)
    {
        var source = new BSplineSurface(2, 1,
            [new(-1, 0, 0), new(-1, 1, 0), new(-leg, 0, 0), new(-.5, 1, 0), new(0, 0, 0), new(0, 1, 0)],
            Along, Across);
        var result = source.ExtendBoundaryByCertifiedDistance(.08, High, Curvature);
        await Assert.That(result.Status).IsEqualTo(CertifiedSurfaceExtensionStatus.Extended);
        var strip = result.Surface ?? throw new InvalidOperationException();
        var step = strip.DomainU.End - 1;
        // For step s the quadratic C2 solve gives X = -s² + 2leg·s(1+s)
        // at v = 0, and X = s at v = 1. The midpoint grows up to s >= .5.
        var low = -step * step + 2 * leg * step * (1 + step);
        await Assert.That(step).IsGreaterThan(0d);
        await Assert.That(step).IsLessThan(.5);
        await Assert.That(strip.Evaluate(1 + step, 0).X).IsEqualTo(low).Within(1e-12);
        await Assert.That(strip.Evaluate(1 + step, 1).X).IsEqualTo(step).Within(1e-12);
        await Assert.That(.5 * (step + low)).IsEqualTo(.08).Within(1e-9);
        await Assert.That(source.IsExtensionDistanceUniform(High)).IsFalse();
        await Assert.That(result.MaximumConstructionError!.Value).IsLessThanOrEqualTo(.08e-6);
    }

    [Test]
    public async Task Should_keep_both_derivatives_for_the_cubic_with_a_shorter_last_span()
    {
        var source = new BSplineSurface(3, 1,
            [new(0, 0, 0), new(0, 0, 1), new(1, 2, 0), new(1, 2, 1), new(2, -1, 0), new(2, -1, 1),
             new(3, 1, 0), new(3, 1, 1), new(4, .5, 0), new(4, .5, 1)],
            [0, 0, 0, 0, .4, 1, 1, 1, 1], Across);
        var result = source.ExtendBoundaryByCertifiedDistance(2, High, Curvature);
        var after = result.Surface ?? throw new InvalidOperationException();
        var left = after.EvaluateJet(1, .5, SplineKnotSide.Left);
        var right = after.EvaluateJet(1, .5, SplineKnotSide.Right);
        await Assert.That(left.DerivativeU.Subtract(right.DerivativeU).Length).IsLessThan(1e-12);
        var difference = left.DerivativeUU.Subtract(right.DerivativeUU).Length;
        await Assert.That(difference).IsLessThan(1e-9 * Math.Max(1, left.DerivativeUU.Length));
        await Assert.That(result.Length!.Value.Converged).IsTrue();
        await Assert.That(after.ControlPoints[..10].SequenceEqual(source.ControlPoints)).IsTrue();
    }

    [Test]
    public async Task Should_keep_the_rational_circle_after_matching_the_second_homogeneous_control()
    {
        var w = Math.Sqrt(.5);
        var source = new BSplineSurface(2, 1,
            [new(2, 0, 0), new(2, 0, 1), new(2, 2, 0), new(2, 2, 1), new(0, 2, 0), new(0, 2, 1)],
            Along, Across, [1, 1, w, w, 1, 1]);
        var result = source.ExtendBoundaryByCertifiedDistance(1, High, Curvature);
        var after = result.Surface ?? throw new InvalidOperationException();
        for (var i = 0; i <= 8; i++)
        {
            var point = after.Evaluate(double.Lerp(1, after.DomainU.End, i / 8d), .5);
            await Assert.That(double.Hypot(point.X, point.Y)).IsEqualTo(2d).Within(1e-11);
        }
        await Assert.That(after.Weights[..6].SequenceEqual(source.Weights)).IsTrue();
    }
}
