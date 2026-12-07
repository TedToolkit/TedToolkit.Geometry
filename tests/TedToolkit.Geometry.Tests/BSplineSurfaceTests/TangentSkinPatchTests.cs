namespace TedToolkit.Geometry.Tests.BSplineSurfaceTests;

internal sealed class TangentSkinPatchTests
{
    [Test]
    [Arguments(CurveEnd.Start, false)]
    [Arguments(CurveEnd.End, false)]
    [Arguments(CurveEnd.Start, true)]
    [Arguments(CurveEnd.End, true)]
    public async Task Should_preserve_both_rims_and_blend_their_cartesian_points_with_the_prescribed_end_derivative(
        CurveEnd end, bool secondRational)
    {
        var a = new BSplineCurve(2, [new(0, 0, 0), new(.4, 2, 0), new(1, 0, 0)], [2, 2, 2, 5, 5, 5], [1, .5, 2]);
        var b = new BSplineCurve(2, [new(-1, 0, 2), new(.4, -1, 2), new(2, 1, 2)], [0, 0, 0, 1, 1, 1],
            secondRational ? [1, 3, .75] : []).InsertKnot(.4);
        var derivative = new Vector3d(.4, -.2, 3.2);
        var surface = BSplineSurface.CreateTangentSkinPatch(a, b, end, derivative);
        const double v = .37;
        foreach (var u in new[] { 0d, .05, .27, .4, .66, .95, 1 })
        {
            var source = a.Evaluate(double.Lerp(2, 5, u));
            var target = b.Evaluate(u);
            var control = end == CurveEnd.Start ? source.Along(derivative, .5) : target.Along(derivative, -.5);
            var expected = source.Along(control.OffsetFrom(source), 2 * v * (1 - v)).Along(target.OffsetFrom(source), v * v);
            await Assert.That(surface.Evaluate(u, 0).OffsetFrom(source).Length).IsLessThan(1e-11);
            await Assert.That(surface.Evaluate(u, 1).OffsetFrom(target).Length).IsLessThan(1e-11);
            await Assert.That(surface.Evaluate(u, v).OffsetFrom(expected).Length).IsLessThan(1e-11);
            var tangent = surface.EvaluateWithDerivatives(u, end == CurveEnd.Start ? 0 : 1).DerivativeV;
            await Assert.That(tangent.Subtract(derivative).Length).IsLessThan(1e-11);
        }
        await Assert.That(() => BSplineSurface.CreateTangentSkinPatch(a, b, end, default)).Throws<ArgumentOutOfRangeException>();
    }

    [Test]
    [Arguments(.9998, 1.0002)]
    [Arguments(99d, 50d)]
    [Arguments(5e-6, 5e-6)]
    public async Task Should_preserve_conic_weights_across_the_native_range(double firstWeight, double lastWeight)
    {
        double[] knots = [0, 0, 0, 1, 1, 1];
        var first = new BSplineCurve(2, [new(-1, 0, 0), new(0, 2, 0), new(1, 0, 0)], knots, [1, firstWeight, 1]);
        var last = new BSplineCurve(2, [new(-1, 0, 30), new(0, 2, 30), new(1, 0, 30)], knots, [1, lastWeight, 1]);
        var derivative = new Vector3d(0, 0, 10);
        var skin = BSplineSurface.CreateTangentSkinPatch(first, last, CurveEnd.Start, derivative);

        var expected = new Point3d(0, .75 * (2 * firstWeight / (1 + firstWeight)) + .25 * (2 * lastWeight / (1 + lastWeight)), 10);
        await Assert.That(skin.Evaluate(.5, .5).OffsetFrom(expected).Length).IsLessThan(1e-10);
        await Assert.That(skin.EvaluateWithDerivatives(.5, 0).DerivativeV.Subtract(derivative).Length).IsLessThan(1e-10);
    }

    [Test]
    public async Task Should_refine_a_chord_hull_that_contains_zero_before_accepting_a_lower_bound()
    {
        double[] knots = [0, 0, 0, 1, 1, 1];
        var first = new BSplineCurve(2, [default, default, default], knots);
        var last = new BSplineCurve(2, [new(-1, 0, 0), new(0, 0, 2), new(1, 0, 0)], knots);
        var z = new RoundedVector3d(new Vector3d(0, 0, 1));
        var scale = BrepPrimitives.ReadTangentSkinChordScale((first, last), z, z, 1, 1, default);

        await Assert.That(scale).IsGreaterThan(0);
        await Assert.That(scale).IsLessThanOrEqualTo((Math.Sqrt(5) - 1) / 2);
        await Assert.That(() => BrepPrimitives.ReadTangentSkinChordScale((first, first), z, z, 1, 1, default))
            .Throws<ArithmeticException>();
    }
}
