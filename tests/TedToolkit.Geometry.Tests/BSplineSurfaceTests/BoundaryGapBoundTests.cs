// Adapts the boundary gap tests in solidcore/src/nurbs/b_spline_surface/closure.rs.

namespace TedToolkit.Geometry.Tests.BSplineSurfaceTests;

internal sealed class BoundaryGapBoundTests
{
    [Test]
    [Arguments(0, false)]
    [Arguments(3e-4, false)]
    [Arguments(3e-4, true)]
    [Arguments(2.409919865102884e-181, false)]
    public async Task Should_enclose_the_entire_translated_boundary(double shift, bool transpose)
    {
        var surface = Tube(shift);
        if (transpose)
            surface = surface.SwapUV();
        var axis = transpose ? SurfaceParameterAxis.V : SurfaceParameterAxis.U;
        await Assert.That(surface.TryGetBoundaryGapBound(axis, out var bound)).IsTrue();
        await Assert.That(bound).IsGreaterThanOrEqualTo(shift);
        await Assert.That(bound).IsLessThanOrEqualTo(shift * (1 + 1e-13));
        await Assert.That(surface.ClosesWithin(axis, shift * (1 + 1e-13))).IsTrue();
        if (shift > 0)
            await Assert.That(surface.ClosesWithin(axis, shift / 2)).IsFalse();
    }

    [Test]
    public async Task Should_charge_a_boundary_weight_change_even_when_all_cartesian_controls_match()
    {
        var boundary = Tube(0, [1, 1, 1, 1, 1, 2]);
        await Assert.That(boundary.TryGetBoundaryGapBound(SurfaceParameterAxis.U, out var bound)).IsTrue();
        var observed = boundary.Evaluate(1, .5).OffsetFrom(boundary.Evaluate(0, .5)).Length;
        await Assert.That(observed).IsEqualTo(1d / 6).Within(1e-14);
        await Assert.That(bound).IsGreaterThanOrEqualTo(observed);
        await Assert.That(boundary.ClosesWithin(SurfaceParameterAxis.U, bound)).IsFalse();

        var rational = Tube(0, [1, 2, 1, 1, 1, 2]);
        await Assert.That(rational.TryGetBoundaryGapBound(SurfaceParameterAxis.U, out var exact)).IsTrue();
        await Assert.That(exact).IsEqualTo(0);
        await Assert.That(rational.ClosesWithin(SurfaceParameterAxis.U, 0)).IsTrue();
    }

    [Test]
    public async Task Should_refuse_unclamped_axes_and_weight_arithmetic_without_a_finite_bound()
    {
        var original = Tube(0);
        var unclamped = BSplineSurface.CreateUnclamped(2, 1, original.ControlPoints, original.KnotsU, [-1d, 0, 1, 2]);
        await Assert.That(unclamped.TryGetBoundaryGapBound(SurfaceParameterAxis.U, out _)).IsFalse();
        await Assert.That(original.ClosesWithin(SurfaceParameterAxis.U, double.NaN)).IsFalse();

        var subnormal = Tube(0, [1, 1, double.Epsilon, 1, 1, 1]);
        var wideRatios = Tube(0, [1e-200, 1, 1, 1, 1e200, 1]);
        await Assert.That(subnormal.TryGetBoundaryGapBound(SurfaceParameterAxis.U, out _)).IsFalse();
        await Assert.That(wideRatios.TryGetBoundaryGapBound(SurfaceParameterAxis.U, out _)).IsFalse();
    }

    private static BSplineSurface Tube(double shift, ReadOnlySpan<double> weights = default) =>
        new(2, 1, [new(1, 0, 0), new(1, 0, 1), new(5, 5, 0), new(5, 5, 1), new(1, shift, 0), new(1, shift, 1)],
            [0, 0, 0, 1, 1, 1], [0, 0, 1, 1], weights);
}
