// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts surface/surface/fold_certificate.rs::analytic::{certify,cos_extremes}.

namespace TedToolkit.Geometry.Tests;

internal sealed class SurfaceFoldAnalyticPinTests
{
    [Test]
    [Arguments(1)]
    [Arguments(-1)]
    public async Task Should_decide_a_spherical_normal_only_outside_the_absolute_rounding_band(int direction)
    {
        var sphere = new SphereSurface3d(Frame3d.Identity, 2);
        var original = Latitude(0);
        var pole = Latitude(Math.PI / 2);
        await Assert.That(Check(original, Latitude(Math.PI / 2 - 1e-13))).IsEqualTo(SurfaceFoldStatus.Proved);
        await Assert.That(Check(original, Latitude(Math.PI / 2 - 1e-15))).IsEqualTo(SurfaceFoldStatus.AnalyticVanishes);
        await Assert.That(Check(original, Latitude(Math.PI / 2 + 1e-15))).IsEqualTo(SurfaceFoldStatus.AnalyticVanishes);
        await Assert.That(Check(original, Latitude(Math.PI / 2 + 1e-13))).IsEqualTo(SurfaceFoldStatus.AnalyticTurnsBack);
        await Assert.That(Check(pole, pole)).IsEqualTo(SurfaceFoldStatus.Proved);

        Bounds2d Latitude(double reach) => direction > 0 ? new(0, -.25, 1, reach) : new(0, -reach, 1, .25);
        SurfaceFoldStatus Check(Bounds2d natural, Bounds2d domain) =>
            SurfaceContinuationValidation.CertifyNoFold(sphere, natural, domain).Status;
    }

    [Test]
    [Arguments(0d)]
    [Arguments(1.5707963267948966)]
    public async Task Should_use_the_tube_phase_and_the_rounding_allowance_at_an_interior_extreme(double phase)
    {
        var v = Math.PI - phase;
        var natural = new Bounds2d(0, v - 1, 1, v - .5);
        var whole = new Bounds2d(0, v - 1, 1, v + .5);
        var almostHorn = new TorusSurface3d(Frame3d.Identity, Math.BitIncrement(1), 1, phase);
        var failure = SurfaceContinuationValidation.CertifyNoFold(almostHorn, natural, whole);
        await Assert.That(failure.Status).IsEqualTo(SurfaceFoldStatus.AnalyticVanishes);
        await Assert.That(failure.Parameters!.Value.Y).IsEqualTo(v);
        var clear = new TorusSurface3d(Frame3d.Identity, 1 + 1e-13, 1, phase);
        await Assert.That(SurfaceContinuationValidation.CertifyNoFold(clear, natural, whole).IsProved).IsTrue();
    }

    [Test]
    public async Task Should_account_for_the_signed_major_radius_and_for_overflow_of_the_area_factor()
    {
        var natural = new Bounds2d(0, -Math.PI, 1, -2.5);
        var continued = new Bounds2d(0, -Math.PI, 1, Math.PI);
        var spindle = new ToroidalSurface3d(Frame3d.Identity, -1, 2);
        var fold = SurfaceContinuationValidation.CertifyNoFold(spindle, natural, continued);
        await Assert.That(fold.Status).IsEqualTo(SurfaceFoldStatus.AnalyticTurnsBack);
        await Assert.That(fold.Parameters!.Value.Y).IsEqualTo(0d);

        var sphere = new SphereSurface3d(Frame3d.Identity, 1e200);
        var box = new Bounds2d(0, 0, 1, 1);
        var overflow = SurfaceContinuationValidation.CertifyNoFold(sphere, box, box);
        await Assert.That(overflow.Status).IsEqualTo(SurfaceFoldStatus.LimitReached);
    }
}
