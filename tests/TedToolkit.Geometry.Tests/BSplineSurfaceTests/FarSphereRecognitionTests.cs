// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts solidcore/tests/far_sphere_recognised.rs.

namespace TedToolkit.Geometry.Tests.BSplineSurfaceTests;

internal sealed class FarSphereRecognitionTests
{
    /// <summary>Certifies the pinned size and translation combinations with either authored orientation.</summary>
    [Test]
    [Arguments(.001, 0d)]
    [Arguments(.001, 37d)]
    [Arguments(1d, 0d)]
    [Arguments(1d, 37d)]
    [Arguments(2.5, 0d)]
    [Arguments(2.5, 37d)]
    [Arguments(1000d, 0d)]
    [Arguments(1000d, 37d)]
    public async Task Should_certify_a_sphere_at_its_authored_world_scale(double radius, double angle)
    {
        foreach (var offset in new[] { 0d, 1e3, 1e5, 1e6, 1e7 })
        {
            if (offset > 1e9 * radius)
                continue;
            var (surface, frame) = SphereForm(radius, offset, angle);
            await CheckSphere(surface, frame.Origin, radius, $"r={radius:R}, offset={offset:R}, angle={angle:R}");
        }
    }

    /// <summary>Finds the same sphere with the collapsed rows exchanged or the meridian reversed.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_keep_the_same_far_sphere_after_swapping_the_chart(bool reverseMeridian)
    {
        const double radius = .001;
        var (surface, frame) = SphereForm(radius, 1e6, 37);
        var changed = (reverseMeridian ? surface.ReverseV() : surface).SwapUV();
        var sphere = await CheckSphere(changed, frame.Origin, radius, $"reverse meridian={reverseMeridian}");
        await Assert.That(Math.Abs(frame.ZAxis.Dot(sphere.Frame.ZAxis))).IsGreaterThan(1 - 1e-12);
    }

    /// <summary>Refuses an altered original net even when the two boundary poles still give the expected diameter.</summary>
    [Test]
    [Arguments(2.5, 0d, 0d)]
    [Arguments(2.5, 1e3, 0d)]
    [Arguments(2.5, 1e4, 0d)]
    [Arguments(2.5, 1e5, 0d)]
    [Arguments(2.5, 1e6, 0d)]
    [Arguments(.001, 1e6, 37d)]
    public async Task Should_refuse_a_control_perturbation_with_the_poles_unchanged(double radius, double offset,
        double angle)
    {
        var (form, _) = SphereForm(radius, offset, angle);
        var controls = form.ControlPoints.ToArray();
        var middle = form.ControlPointCountU / 2 * form.ControlPointCountV + form.ControlPointCountV / 2;
        controls[middle] = controls[middle] with { X = controls[middle].X + 1e-3 };
        var changed = new BSplineSurface(form.DegreeU, form.DegreeV, controls, form.KnotsU, form.KnotsV, form.Weights);
        await Assert.That(changed.TryRecognizeAnalyticSupport(0, out _)).IsFalse();
    }

    private static (BSplineSurface Surface, Frame3d Frame) SphereForm(double radius, double offset, double angle)
    {
        var translation = new Vector3d(offset, offset, offset + 10);
        var rotation = Frame3d.Identity.Rotate(new(1, 1, 1), angle * (Math.PI / 180));
        var surface = SurfaceOfRevolution3d.CreateSphere(rotation, radius).ToBSplineSurface()
            .Transform(Transform3d.Identity.Translate(translation));
        return (surface, rotation.Translate(translation));
    }

    private static async Task<SphereSurface3d> CheckSphere(BSplineSurface surface, Point3d expectedCenter,
        double radius, string scenario)
    {
        await Assert.That(surface.TryRecognizeAnalyticSupport(0, out var recognition)).IsTrue().Because(scenario);
        await Assert.That(recognition!.IsCertified).IsTrue().Because(scenario);
        await Assert.That(recognition.Support is SphereSurface3d).IsTrue().Because(scenario);

        var sphere = (SphereSurface3d)recognition.Support;
        var allowance = NativePositionAllowance(surface, radius);
        await Assert.That(sphere.Frame.Origin.OffsetFrom(expectedCenter).Length).IsLessThanOrEqualTo(allowance)
            .Because(scenario);
        await Assert.That(Math.Abs(sphere.Radius - radius)).IsLessThanOrEqualTo(allowance).Because(scenario);
        return sphere;
    }

    private static double NativePositionAllowance(BSplineSurface surface, double radius)
    {
        // The native regression expresses the half-meridian angle allowance as position.
        var first = surface.Evaluate(surface.DomainU.Start, surface.DomainV.Start);
        var last = surface.Evaluate(surface.DomainU.End, surface.DomainV.End);
        var magnitude = 1 + Math.Max(first.MaximumMagnitude, last.MaximumMagnitude) + 2 * radius;
        var position = (6.02 * 1.75 * (Gamma(96) + Gamma(33)) + 3.5 * Gamma(4)) * magnitude;
        return (position + Gamma(31) * Math.PI * radius) * 1.001 * (1 + Gamma(16));

        static double Gamma(int count)
        {
            var error = count * 1.1102230246251565e-16;
            return error / (1 - error);
        }
    }
}
