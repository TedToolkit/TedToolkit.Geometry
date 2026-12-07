// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the two-sided STEP inversion regressions in surface/surf_of_revolution/p1.rs.

namespace TedToolkit.Geometry.Tests;

internal sealed class SurfaceOfRevolutionInversionTests
{
    [Test]
    [Arguments("positive", 0d, 2d, 1d)]
    [Arguments("negative", 0d, -2d, -3d)]
    [Arguments("negative-seam", -2d, 0d, -3d)]
    [Arguments("high-seam", 2d, 0d, 1d)]
    [Arguments("near-seam", 2d, -5e-10, 1d)]
    [Arguments("pole", 0d, 0d, -1d)]
    [Arguments("window-copy", 1.4142135623730951, 1.4142135623730951, 1d)]
    [Arguments("outside-sweep", 0d, 2d, 1d)]
    [Arguments("off-profile", 0d, 2d, 1.1)]
    public async Task Should_invert_both_halves_of_the_pinned_meridian(string key, double x, double y, double z)
    {
        var reference = await SolidCoreReference.ReadObservations("revolution_inversion", "TEDTOOLKIT_REVOLUTION_INVERSION_REFERENCE");
        var native = reference[key];
        var generator = new LineSegment3d(new(-2, 0, -3), new(2, 0, 1)).ToBSplineCurve();
        var surface = new SurfaceOfRevolution3d(Frame3d.Identity, generator);
        if (key is "window-copy" or "outside-sweep")
            surface = surface.WithStepDomain(new(300, 0, 430, 1));
        Point2d? hint = key == "high-seam" ? new(310, 1) : null;
        var point = new Point3d(x, y, z);

        var inverted = surface.TryInvertStepPoint(point, out var result, 1e-9, hint);

        await Assert.That(inverted).IsEqualTo(native[0] == 1);
        if (!inverted)
        {
            await Assert.That(result).IsEqualTo(default(RevolutionStepInversion));
            return;
        }
        await Assert.That(result.Parameters.X).IsEqualTo(native[1]).Within(1e-9);
        await Assert.That(result.Parameters.Y).IsEqualTo(native[2]).Within(1e-9);
        await Assert.That((int)result.Location).IsEqualTo((int)native[3]);
        await Assert.That(surface.EvaluateStep(result.Parameters.X, result.Parameters.Y).OffsetFrom(point).Length).IsLessThan(1e-9);
    }

    [Test]
    public async Task Should_keep_the_authored_profile_as_the_zero_angle_off_the_meridian()
    {
        var reference = await SolidCoreReference.ReadObservations("revolution_inversion", "TEDTOOLKIT_REVOLUTION_INVERSION_REFERENCE");
        var native = reference["off-meridian"];
        var generator = new LineSegment3d(new(2, 1, 0), new(4, 2, 3)).ToBSplineCurve();
        var surface = new SurfaceOfRevolution3d(Frame3d.Identity, generator);
        var point = surface.EvaluateStep(36, .4);

        await Assert.That(surface.TryInvertStepPoint(point, out var result, 1e-9)).IsEqualTo(native[0] == 1);
        var profileAzimuth = Math.Atan2(1, 2) * (180 / Math.PI);
        await Assert.That(result.Parameters.X + profileAzimuth).IsEqualTo(native[1]).Within(1e-8);
        await Assert.That(result.Parameters.Y).IsEqualTo(native[2]).Within(1e-9);
        await Assert.That((int)result.Location).IsEqualTo((int)native[3]);
        await Assert.That(surface.EvaluateStep(result.Parameters.X, result.Parameters.Y).OffsetFrom(point).Length).IsLessThan(1e-9);
    }

    [Test]
    public async Task Should_select_the_two_upper_torus_seam_copies_in_a_placed_frame()
    {
        var frame = Frame3d.Identity.Translate(new(5, -11, 17));
        var surface = SurfaceOfRevolution3d.CreateTorus(frame, 4, 1);
        var point = surface.EvaluateStep(0, 0);

        await Assert.That(surface.TryInvertStepPoint(point, out var result, parameterHint: new(310, 310))).IsTrue();
        await Assert.That(result.Parameters).IsEqualTo(new Point2d(360, 360));
        await Assert.That(result.Location).IsEqualTo(RevolutionPointLocation.UvSeam);
        await Assert.That(surface.EvaluateStep(360, 360)).IsEqualTo(point);
    }

    [Test]
    [Arguments("unbounded-spline-sweep", 0d, 3.25, 1d)]
    [Arguments("unbounded-above", 0d, 6.29, 2.6)]
    [Arguments("unbounded-below", -1.49, 0d, -.6)]
    [Arguments("unbounded-off-spline", 0d, 6.29, 2.7)]
    public async Task Should_search_the_underlying_spline_before_clipping_its_sweep(string key, double x, double y, double z)
    {
        var profile = new BSplineCurve(2, [new(2, 0, 0), new(3, 0, 1), new(5, 0, 2)], [0, 0, 0, 1, 1, 1]);
        var support = new SurfaceOfRevolution3d(Frame3d.Identity, profile);
        var trimmed = support.WithStepDomain(new(300, .2, 430, .4));
        var point = new Point3d(x, y, z);

        await Assert.That(trimmed.TryInvertStepPoint(point, out _, 1e-9)).IsFalse();
        var result = await VerifyUnbounded(trimmed, point, key);
        if (result is { } solution)
        {
            var parameters = solution.Parameters;
            await Assert.That(support.EvaluateStep(parameters.X % 360, parameters.Y).OffsetFrom(point).Length).IsLessThan(1e-9);
        }
    }

    [Test]
    [Arguments("unbounded-negative-side", 0d, -3d, -4d)]
    [Arguments("unbounded-near-upper", 2d, -5e-10, 1d)]
    public async Task Should_extend_an_analytic_generating_line_and_choose_the_lower_seam_copy(string key, double x, double y, double z)
    {
        var profile = new LineSegment3d(new(-2, 0, -3), new(2, 0, 1));
        var support = SurfaceOfRevolution3d.CreateFromLineSegment(Frame3d.Identity, profile).WithStepDomain(new(0, .1, 360, .9));
        var point = new Point3d(x, y, z);

        await Assert.That(support.TryInvertStepPoint(point, out _, 1e-9)).IsFalse();
        var result = (await VerifyUnbounded(support, point, key))!.Value;
        var uv = result.Parameters;
        var reopened = support.WithStepDomain(new(uv.X - 10, uv.Y - .1, uv.X + 10, uv.Y + .1));
        await Assert.That(reopened.EvaluateStep(uv.X, uv.Y).OffsetFrom(point).Length).IsLessThan(1e-9);
        await Assert.That(reopened.TryInvertStepPoint(point, out _, 1e-9)).IsTrue();
    }

    [Test]
    [Arguments("unbounded-cylinder", 0d, 2d, -4d)]
    [Arguments("unbounded-far-cone", 0d, -1d, -6d)]
    [Arguments("unbounded-torus", 0d, 4d, -1d)]
    [Arguments("unbounded-sphere-pole", 0d, 0d, -2d)]
    public async Task Should_invert_the_analytic_carrier_outside_the_active_window(string key, double x, double y, double z)
    {
        var frame = Frame3d.Identity;
        var support = key switch
        {
            "unbounded-cylinder" => SurfaceOfRevolution3d.CreateBoundedCylinder(frame, 2, 2).WithStepDomain(new(300, 0, 430, 2)),
            "unbounded-far-cone" => SurfaceOfRevolution3d.CreateCone(frame, 2, 3, 2),
            "unbounded-torus" => SurfaceOfRevolution3d.CreateTorus(frame, 4, 1).WithStepDomain(new(0, 0, 100, 110)),
            _ => SurfaceOfRevolution3d.CreateSphere(frame, 2).WithStepDomain(new(20, -45, 100, 45)),
        };
        var point = new Point3d(x, y, z);

        await Assert.That(support.TryInvertStepPoint(point, out _, 1e-9)).IsFalse();
        await VerifyUnbounded(support, point, key);
    }

    private static async Task<RevolutionStepInversion?> VerifyUnbounded(SurfaceOfRevolution3d support, Point3d point, string key)
    {
        var reference = await SolidCoreReference.ReadObservations("revolution_inversion", "TEDTOOLKIT_REVOLUTION_INVERSION_REFERENCE");
        var native = reference[key];
        var found = support.TryInvertStepPointUnbounded(point, out var actual, 1e-9);
        await Assert.That(found).IsEqualTo(native[0] == 1);
        if (!found)
        {
            await Assert.That(actual).IsEqualTo(default(RevolutionStepInversion));
            return null;
        }
        await Assert.That(actual.Parameters.X).IsEqualTo(native[1]).Within(1e-9);
        await Assert.That(actual.Parameters.Y).IsEqualTo(native[2]).Within(1e-9);
        await Assert.That((int)actual.Location).IsEqualTo((int)native[3]);
        return actual;
    }
}
