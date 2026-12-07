namespace TedToolkit.Geometry.Tests.BSplineSurfaceTests;

internal sealed class AnalyticSplineSupportFittingTests
{
    [Test]
    public async Task Should_distinguish_a_rectangular_plane_certificate_from_a_sampled_planar_fit()
    {
        var plane = new BSplineSurface(1, 1, [new(8, 9, 2), new(8, 10, 2), new(9, 9, 2), new(9, 10, 2)],
            [0, 0, 1, 1], [0, 0, 1, 1]);
        await Assert.That(plane.TryRecognizeAnalyticSupport(0, out var exact)).IsTrue();
        await Assert.That(exact!.Support is PlanarSurface3d).IsTrue();
        await Assert.That(exact.IsCertified).IsTrue();

        var points = plane.ControlPoints.ToArray();
        points[^1] = points[^1] with { Z = 2 + .0001 };
        var warped = new BSplineSurface(1, 1, points, plane.KnotsU, plane.KnotsV);
        await Assert.That(warped.TryRecognizeAnalyticSupport(0, out _)).IsFalse();
        await Assert.That(warped.TryRecognizeAnalyticSupport(1e-8, out _)).IsFalse();
        await Assert.That(warped.TryRecognizeAnalyticSupport(.001, out var fitted)).IsTrue();
        await Assert.That(fitted!.Support is PlanarSurface3d).IsTrue();
        await Assert.That(fitted.IsCertified).IsFalse();
        await Assert.That(fitted.MaximumSampleDeviation!.Value).IsGreaterThan(0);
        await Assert.That(fitted.MaximumSampleDeviation!.Value).IsLessThan(.001);
    }

    [Test]
    public async Task Should_fit_a_translated_near_sphere_from_its_normal_lines()
    {
        var center = new Point3d(800, -401, 28);
        var frame = Frame3d.Identity.Translate(center.OffsetFrom(default));
        var sphere = SurfaceOfRevolution3d.CreateSphere(frame, 5).ToBSplineSurface();
        await Assert.That(sphere.TryRecognizeAnalyticSupport(0, out var exact)).IsTrue();
        await Assert.That(exact!.Support is SphereSurface3d).IsTrue();
        await Assert.That(exact.IsCertified).IsTrue();

        var points = sphere.ControlPoints.ToArray();
        var middle = (sphere.ControlPointCountU / 2) * sphere.ControlPointCountV + sphere.ControlPointCountV / 2;
        points[middle] = points[middle] with { X = points[middle].X + .005 };
        var disturbed = new BSplineSurface(sphere.DegreeU, sphere.DegreeV, points, sphere.KnotsU, sphere.KnotsV, sphere.Weights);
        await Assert.That(disturbed.TryRecognizeAnalyticSupport(0, out _)).IsFalse();
        await Assert.That(disturbed.TryRecognizeAnalyticSupport(1e-5, out _)).IsFalse();
        await Assert.That(disturbed.TryRecognizeAnalyticSupport(.01, out var approximate)).IsTrue();
        await Assert.That(approximate!.Support is SphereSurface3d).IsTrue();
        await Assert.That(approximate.IsCertified).IsFalse();
        var fit = (SphereSurface3d)approximate.Support;
        await Assert.That(fit.Frame.Origin.OffsetFrom(center).Length).IsLessThan(.002);
        await Assert.That(fit.Radius).IsEqualTo(5).Within(.002);
        await Assert.That(approximate.MaximumSampleDeviation!.Value).IsGreaterThan(0);
        await Assert.That(approximate.MaximumSampleDeviation!.Value).IsLessThan(.01);
    }

    [Test]
    public async Task Should_refuse_a_collapsed_net_and_allow_cancelling_the_fit()
    {
        var point = new Point3d(4, 5, 8);
        var degenerate = new BSplineSurface(1, 1, [point, point, point, point], [0, 0, 1, 1], [0, 0, 1, 1]);
        await Assert.That(degenerate.TryRecognizeAnalyticSupport(.1, out _)).IsFalse();
        await Assert.That(() => degenerate.TryRecognizeAnalyticSupport(-1, out _)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => degenerate.TryRecognizeAnalyticSupport(.1, out _, new(canceled: true))).Throws<OperationCanceledException>();
    }
}
