// Adapts the smooth seam regressions in solidcore/src/surface/spline_seam.rs.

namespace TedToolkit.Geometry.Tests.BSplineSurfaceTests;

internal sealed class SmoothSplineSeamTests
{
    private static ReadOnlySpan<double> ProfileKnots => [0, 0, 0, 0, 1, 1, 1, 2, 2, 2, 3, 3, 3, 4, 4, 4, 4];

    [Test]
    [Arguments(false, false)]
    [Arguments(true, false)]
    [Arguments(false, true)]
    public async Task Should_move_the_smooth_seam_without_changing_the_points_or_partials(bool swap, bool rational)
    {
        var original = Outline(rational);
        if (swap)
            original = original.SwapUV();
        var moved = original.TryMoveSmoothSeam(swap ? SurfaceParameterAxis.V : SurfaceParameterAxis.U, 1.5, 1e-9, out var shifted);
        await Assert.That(moved).IsTrue();
        var surface = swap ? shifted!.SwapUV() : shifted!;
        var reference = swap ? original.SwapUV() : original;

        await Assert.That(surface.DomainU).IsEqualTo((1.5, 5.5));
        await Assert.That(surface.DomainV).IsEqualTo(reference.DomainV);
        await Assert.That(surface.Weights.IsEmpty).IsEqualTo(!rational);
        for (var i = 0; i <= 40; i++)
        foreach (var v in new[] { 0d, .3, 1d })
        {
            var u = 1.5 + i / 10d;
            var source = reference.EvaluateWithDerivatives(u > 4 ? u - 4 : u, v);
            var result = surface.EvaluateWithDerivatives(u, v);
            await Assert.That(result.Point.OffsetFrom(source.Point).Length).IsLessThan(1e-12);
            await Assert.That(result.DerivativeU.Subtract(source.DerivativeU).Length).IsLessThan(1e-11);
            await Assert.That(result.DerivativeV.Subtract(source.DerivativeV).Length).IsLessThan(1e-11);
        }
        await Assert.That(surface.Evaluate(1.5, .5)).IsEqualTo(surface.Evaluate(5.5, .5));
    }

    [Test]
    public async Task Should_use_the_old_end_row_when_the_original_seam_gap_is_inside_tolerance()
    {
        var original = Outline(false);
        var points = original.ControlPoints.ToArray();
        points[0] = new(2, -2e-8, 0);
        var nearClosed = new BSplineSurface(3, 1, points, ProfileKnots, original.KnotsV);
        await Assert.That(nearClosed.TryMoveSmoothSeam(SurfaceParameterAxis.U, 1.5, 1e-8, out _)).IsFalse();
        await Assert.That(nearClosed.TryMoveSmoothSeam(SurfaceParameterAxis.U, 1.5, 1e-7, out var moved)).IsTrue();
        await Assert.That(moved!.Evaluate(4, 0)).IsEqualTo(nearClosed.Evaluate(4, 0));
        await Assert.That(moved.Evaluate(4.1, 0).OffsetFrom(nearClosed.Evaluate(.1, 0)).Length).IsLessThan(2e-8);
    }

    [Test]
    public async Task Should_refuse_a_crease_open_seam_or_inconsistent_tangent_scale()
    {
        var original = Outline(false);
        var points = original.ControlPoints.ToArray();
        points[2] = new(3, 1, 0);
        points[3] = new(3, 1, 1);
        var creased = new BSplineSurface(3, 1, points, ProfileKnots, original.KnotsV);
        points[0] = new(2, -.1, 0);
        var opened = new BSplineSurface(3, 1, points, ProfileKnots, original.KnotsV);
        points = original.ControlPoints.ToArray();
        points[2] = new(2, 2, 0);
        var independentScales = new BSplineSurface(3, 1, points, ProfileKnots, original.KnotsV);
        var rational = Outline(true);
        var weights = rational.Weights.ToArray();
        weights[^1] *= 1.001;
        var differentWeights = new BSplineSurface(3, 1, rational.ControlPoints, ProfileKnots, rational.KnotsV, weights);
        var unclampedKnots = ProfileKnots.ToArray();
        unclampedKnots[0] = -1;
        var unclamped = BSplineSurface.CreateUnclamped(3, 1, original.ControlPoints, unclampedKnots, original.KnotsV);

        foreach (var invalid in new[] { creased, opened, independentScales, differentWeights, unclamped })
            await Assert.That(invalid.TryMoveSmoothSeam(SurfaceParameterAxis.U, 1.5, 1e-9, out _)).IsFalse();
        foreach (var parameter in new[] { -1d, 0d, 4d, 5d, double.NaN })
            await Assert.That(original.TryMoveSmoothSeam(SurfaceParameterAxis.U, parameter, 1e-9, out _)).IsFalse();
        await Assert.That(original.TryMoveSmoothSeam(SurfaceParameterAxis.U, 1.5, double.PositiveInfinity, out _)).IsFalse();
        await Assert.That(original.TryMoveSmoothSeam(SurfaceParameterAxis.U, 1.5, -1, out _)).IsFalse();
    }

    [Test]
    public async Task Should_move_the_generator_of_a_linear_extrusion()
    {
        var profile = new BSplineCurve(3, Profile(), ProfileKnots);
        var original = new LinearExtrusionSurface3d(profile, new(1, 2, 3));
        await Assert.That(original.TryMoveSmoothSeam(1.5, 1e-9, out var shifted)).IsTrue();
        var result = shifted!;
        await Assert.That(result.TranslationPerUnit).IsEqualTo(original.TranslationPerUnit);
        await Assert.That(result.Profile.DomainStart).IsEqualTo(1.5);
        await Assert.That(result.Profile.DomainEnd).IsEqualTo(5.5);
        foreach (var u in new[] { 1.5, 2.3, 4, 4.37, 5.5 })
        {
            var expected = original.EvaluateWithDerivatives(u > 4 ? u - 4 : u, -2);
            var actual = result.EvaluateWithDerivatives(u, -2);
            await Assert.That(actual.Point.OffsetFrom(expected.Point).Length).IsLessThan(1e-12);
            await Assert.That(actual.DerivativeU.Subtract(expected.DerivativeU).Length).IsLessThan(1e-11);
            await Assert.That(actual.DerivativeV).IsEqualTo(expected.DerivativeV);
        }
        await Assert.That(original.TryMoveSmoothSeam(4, 1e-9, out _)).IsFalse();
    }

    private static BSplineSurface Outline(bool rational)
    {
        var points = Profile().SelectMany(p => new[] { p, new Point3d(p.X, p.Y, 1) }).ToArray();
        double[] weights = rational ? [1, 1.2, .7, .84, .8, .96, 1, 1.2, .8, .96, .7, .84, 1, 1.2,
            .7, .84, .8, .96, 1, 1.2, .8, .96, .7, .84, 1, 1.2] : [];
        return new(3, 1, points, ProfileKnots, [0, 0, 1, 1], weights);
    }

    private static Point3d[] Profile() =>
    [
        new(2, 0, 0), new(2, 1, 0), new(1, 2, 0), new(0, 2, 0), new(-1, 2, 0), new(-2, 1, 0), new(-2, 0, 0),
        new(-2, -1, 0), new(-1, -2, 0), new(0, -2, 0), new(1, -2, 0), new(2, -1, 0), new(2, 0, 0),
    ];
}
