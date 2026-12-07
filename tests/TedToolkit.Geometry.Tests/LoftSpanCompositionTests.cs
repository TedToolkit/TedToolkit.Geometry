namespace TedToolkit.Geometry.Tests;

internal sealed class LoftSpanCompositionTests
{
    [Test]
    public async Task Should_make_a_native_conic_endpoint_weight_stationary_with_the_requested_speed()
    {
        var original = QuarterCircle();
        var first = new BSplineCurve.LoftSpanEnd(1.3, true);
        var pieces = original.RecomposeLoftSpan([], first, null);
        await Assert.That(pieces).IsNotNull();
        var curve = pieces![0];
        await Assert.That(curve.Degree).IsEqualTo(4);
        await Assert.That(curve.Weights[1] / curve.Weights[0]).IsEqualTo(1).Within(1e-13);
        await Assert.That(curve.EvaluateWithDerivative(0).Derivative.Subtract(original.EvaluateWithDerivative(0).Derivative.Scale(first.Slope)).Length)
            .IsLessThan(1e-12);

        var d1 = 1 - first.Slope * (original.Weights[1] - 1) / 2;
        var n1 = .5 * first.Slope;
        for (var i = 0; i <= 8; i++)
        {
            var t = i / 8d;
            var mid = 2 * t * (1 - t);
            var u = (n1 * mid + t * t) / ((1 - t) * (1 - t) + d1 * mid + t * t);
            await Assert.That(curve.Evaluate(t).OffsetFrom(original.Evaluate(u)).Length).IsLessThan(1e-12);
        }
    }

    [Test]
    public async Task Should_preserve_both_end_speeds_and_continuity_across_two_map_breaks()
    {
        var original = QuarterCircle();
        var pieces = original.RecomposeLoftSpan([.125, .75], new(.9, false), new(1.1, false));
        await Assert.That(pieces).IsNotNull();
        await Assert.That(pieces!.Length).IsEqualTo(3);
        var start = pieces[0].EvaluateWithDerivative(0).Derivative;
        var end = pieces[^1].EvaluateWithDerivative(1, SplineKnotSide.Left).Derivative;
        await Assert.That(start.Subtract(original.EvaluateWithDerivative(0).Derivative.Scale(.9)).Length).IsLessThan(1e-12);
        await Assert.That(end.Subtract(original.EvaluateWithDerivative(1, SplineKnotSide.Left).Derivative.Scale(1.1)).Length).IsLessThan(1e-12);
        foreach (var piece in pieces)
        {
            var point = piece.Evaluate((piece.DomainStart + piece.DomainEnd) / 2);
            await Assert.That(point.OffsetFrom(default).Length).IsEqualTo(2).Within(1e-12);
        }
        for (var i = 1; i < pieces.Length; i++)
        {
            var before = pieces[i - 1].EvaluateWithDerivative(pieces[i].DomainStart, SplineKnotSide.Left);
            var after = pieces[i].EvaluateWithDerivative(pieces[i].DomainStart, SplineKnotSide.Right);
            await Assert.That(after.Point.OffsetFrom(before.Point).Length).IsLessThan(1e-12);
            await Assert.That(after.Derivative.Subtract(before.Derivative).Length).IsLessThan(1e-12);
        }
    }

    [Test]
    public async Task Should_refuse_a_high_weight_map_and_a_nonincreasing_map()
    {
        await Assert.That(QuarterCircle(weight: 10).RecomposeLoftSpan([], new(1, true), null)).IsNull();
        await Assert.That(QuarterCircle().RecomposeLoftSpan([], new(0, false), null)).IsNull();
        await Assert.That(QuarterCircle().RecomposeLoftSpan([.75, .25], new(1, false), new(1, false))).IsNull();
    }

    private static BSplineCurve QuarterCircle(double weight = .7071067811865475244) =>
        new(2, [new(2, 0, 0), new(2, 2, 0), new(0, 2, 0)], [0, 0, 0, 1, 1, 1], [1, weight, 1]);
}
