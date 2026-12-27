// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Exercises surface/extend.rs::mirror and Local::mirrored on cubic curvature spans.

namespace TedToolkit.Geometry.Tests;

internal sealed class CurvatureReachParityTests
{
    [Test]
    [Arguments(1e-180, false, -1d)]
    [Arguments(1e-180, true, -1d)]
    [Arguments(1e-150, true, 1d)]
    public async Task Should_keep_the_cubic_end_reflection_separate_from_the_curvature_control(
        double leg, bool split, double expectedY)
    {
        // The lower row ends along X. With a resolved normal the reflected
        // endpoint retains Y, whereas the point reflection negates it.
        // Opposite Y values cancel in the middle, giving X = 1.5 (u - 1)
        // to within the tiny leg, independently of the chosen last span.
        var source = new BSplineSurface(3, 1,
            [new(0, 1, 0), new(-3, -expectedY, 1), new(-1, 0, 0), new(-1, 0, 1),
             new(-leg, 0, 0), new(-1, 0, 1), new(0, 0, 0), new(0, 0, 1)],
            [0, 0, 0, 0, 1, 1, 1, 1], [0, 0, 1, 1]);
        if (split)
            source = source.InsertKnotU(.5);
        var span = split ? .5 : 1d;
        var strip = await Extend(source, 1.5 * span);
        var tip = strip.Evaluate(strip.DomainU.End, 0);
        await Assert.That(strip.DomainU.End).IsEqualTo(1 + span).Within(1e-9);
        await Assert.That(tip.Y).IsEqualTo(expectedY * span * span * span).Within(1e-9);
        await Assert.That(strip.Evaluate(strip.DomainU.End, .5).X).IsEqualTo(1.5 * span).Within(1e-9);
        var before = strip.EvaluateJet(1, 0, SplineKnotSide.Left);
        var after = strip.EvaluateJet(1, 0, SplineKnotSide.Right);
        await Assert.That(after.DerivativeU.Subtract(before.DerivativeU).Length).IsLessThan(1e-12);
        await Assert.That(after.DerivativeUU.Subtract(before.DerivativeUU).Length).IsLessThan(1e-11);
    }

    [Test]
    public async Task Should_reverse_the_weight_of_the_last_reflected_control_when_the_squared_leg_vanishes()
    {
        // In homogeneous coordinates the new end weights are 2 - .5
        // and .5. The middle has unit weight and remains at Z = .5.
        var source = new BSplineSurface(3, 1,
            [new(0, 3, 0), new(-6, 3, 2), new(-1, 0, 0), new(-1, 0, 1),
             new(-1e-180, 0, 0), new(-1, 0, 1), new(0, 0, 0), new(0, 0, 1)],
            [0, 0, 0, 0, 1, 1, 1, 1], [0, 0, 1, 1], [.5, .5, 1, 1, 1, 1, 1, 1]);
        var strip = await Extend(source, 1.5);
        await Assert.That(strip.DomainU.End).IsEqualTo(2d).Within(1e-9);
        await Assert.That(strip.Weights[..8].SequenceEqual(source.Weights)).IsTrue();
        await Assert.That(strip.Weights[^2]).IsEqualTo(1.5).Within(1e-10);
        await Assert.That(strip.Weights[^1]).IsEqualTo(.5).Within(1e-10);
        await Assert.That(strip.Evaluate(strip.DomainU.End, 0).Y).IsEqualTo(-1d).Within(1e-10);
        await Assert.That(strip.Evaluate(strip.DomainU.End, .5).Z).IsEqualTo(.5).Within(1e-10);
    }

    private static async Task<BSplineSurface> Extend(BSplineSurface source, double distance)
    {
        var result = source.ExtendBoundaryByCertifiedDistance(distance, SurfaceBoundarySides.MaximumU,
            CertifiedSurfaceContinuation.Curvature);
        await Assert.That(result.Status).IsEqualTo(CertifiedSurfaceExtensionStatus.Extended);
        var strip = result.Surface ?? throw new InvalidOperationException();
        await Assert.That(strip.ControlPoints[..source.ControlPoints.Length].SequenceEqual(source.ControlPoints)).IsTrue();
        var length = result.Length!.Value;
        var allowance = Math.Max(1e-9 * distance, length.Truncation + length.Rounding);
        await Assert.That(length.Converged).IsTrue();
        await Assert.That(length.Lower).IsGreaterThanOrEqualTo(distance - allowance);
        await Assert.That(length.Upper).IsLessThanOrEqualTo(distance + allowance);
        await Assert.That(result.MaximumConstructionError!.Value).IsLessThanOrEqualTo(distance * 1e-6);
        return strip;
    }
}
