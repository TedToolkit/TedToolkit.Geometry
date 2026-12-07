namespace TedToolkit.Geometry.Tests;

internal sealed class SurfaceEvaluationPlanDifferentialTests
{
    private static readonly Bounds2d Unit = new(new Point2d(0, 0), new Point2d(1, 1));
    private static readonly Vector3d PositiveZ = new(0, 0, 1);

    [Test]
    public async Task Should_continue_mixed_second_partials_outside_a_spline_rectangle()
    {
        var surface = new BSplineSurface(1, 1, [default, new(0, 1, 0), new(1, 0, 0), new(1, 1, 3)],
            [0, 0, 1, 1], [0, 0, 1, 1]);
        var plan = SurfaceEvaluationPlan.Create(surface, Unit);
        var found = plan.TryEvaluateSecondDerivatives(new(-.5, 1.5), out var jet);
        await Assert.That(found).IsTrue();
        await Assert.That(jet.Position).IsEqualTo(new Point3d(-.5, 1.5, -2.25));
        await Assert.That(jet.DerivativeU).IsEqualTo(new Vector3d(1, 0, 4.5));
        await Assert.That(jet.DerivativeV).IsEqualTo(new Vector3d(0, 1, -1.5));
        await Assert.That(jet.DerivativeUV).IsEqualTo(new Vector3d(0, 0, 3));
        await Assert.That(jet.DerivativeUU).IsEqualTo(default(Vector3d));
        await Assert.That(jet.DerivativeVV).IsEqualTo(default(Vector3d));
        var bounded = SurfaceEvaluationPlan.Create(new PeriodicSplineSurface3d(surface), Unit);
        await Assert.That(bounded.TryEvaluateSecondDerivatives(new(-.5, 1.5), out _)).IsFalse();
    }

    [Test]
    [Arguments(false, -.25)]
    [Arguments(false, -1.5)]
    [Arguments(true, -.25)]
    [Arguments(true, -1.5)]
    public async Task Should_continue_a_rational_revolution_profile_and_refuse_the_weight_zero(bool homogeneous, double parameter)
    {
        var spline = new BSplineCurve(1, [new(2, 0, 0), new(3, 0, 0)], [0, 0, 1, 1], [1, 2]);
        ICurve3d profile = homogeneous ? spline.ToHomogeneousCurve() : spline;
        var plan = SurfaceEvaluationPlan.Create(new PlacedRevolutionSurface3d(profile, default, PositiveZ,
            Transform3d.Identity, profileParameterFirst: true), Unit);
        var found = plan.TryEvaluateSecondDerivatives(new(parameter, 0), out var jet);
        await Assert.That(found).IsTrue();
        var w = 1 + parameter;
        var radius = (2 + 4 * parameter) / w;
        var first = 2 / (w * w);
        var second = -4 / (w * w * w);
        await Assert.That(jet.Position.OffsetFrom(new(radius, 0, 0)).Length).IsLessThan(1e-12);
        await Assert.That(jet.DerivativeU.Subtract(new(first, 0, 0)).Length).IsLessThan(1e-12);
        await Assert.That(jet.DerivativeV.Subtract(new(0, radius, 0)).Length).IsLessThan(1e-12);
        await Assert.That(jet.DerivativeUU.Subtract(new(second, 0, 0)).Length).IsLessThan(1e-12);
        await Assert.That(jet.DerivativeUV.Subtract(new(0, first, 0)).Length).IsLessThan(1e-12);
        await Assert.That(jet.DerivativeVV.Subtract(new(-radius, 0, 0)).Length).IsLessThan(1e-12);
        await Assert.That(plan.TryEvaluateSecondDerivatives(new(-1, 0), out var missing)).IsFalse();
        await Assert.That(missing).IsEqualTo(default(SurfaceDerivatives3d));
    }

    [Test]
    public async Task Should_read_second_partials_when_the_unused_third_derivative_is_outside_double_range()
    {
        var profile = new HomogeneousBSplineCurve(1, [new(new(2, 0, 0), 1), new(new(3e-110, 0, 0), 1e-110)],
            [0, 0, 1, 1]);
        var surface = new PlacedRevolutionSurface3d(profile, default, PositiveZ, Transform3d.Identity, true);
        var plan = SurfaceEvaluationPlan.Create(surface, Unit);
        var found = plan.TryEvaluateSecondDerivatives(new(1, 0), out var jet);
        await Assert.That(found).IsTrue();
        await Assert.That(jet.DerivativeU.X / 1e110).IsEqualTo(1).Within(1e-12);
        await Assert.That(jet.DerivativeUU.X / 1e220).IsEqualTo(2).Within(1e-12);
    }

    [Test]
    public async Task Should_measure_the_bilinear_second_form_including_projected_magnitudes_and_mixed_terms()
    {
        var jet = new SurfaceDerivatives3d(default, new(1, 0, 0), new(0, 1, 0), new(0, 0, 2), new(0, 0, 2), default);
        var first = new Vector3d(2, 3, 5);
        var second = new Vector3d(-4, 2, -8);
        await Assert.That(jet.TryGetSecondFundamentalFormValue(first, second, out var value)).IsTrue();
        await Assert.That(value).IsEqualTo(-32).Within(1e-12);
        await Assert.That(jet.TryGetSecondFundamentalFormValue(second, first, out var reverse)).IsTrue();
        await Assert.That(reverse).IsEqualTo(value).Within(1e-12);
        await Assert.That(jet.TryGetSecondFundamentalFormValue(first, PositiveZ, out var transverse)).IsTrue();
        await Assert.That(transverse).IsEqualTo(0).Within(1e-12);
        var skewed = jet with { DerivativeV = new(1, 1e-10, 0) };
        await Assert.That(skewed.TryGetSecondFundamentalFormValue(first, second, out _)).IsFalse();
        await Assert.That(jet.TryGetSecondFundamentalFormValue(new(double.NaN, 0, 0), second, out _)).IsFalse();
    }
}
