namespace TedToolkit.Geometry.Tests;

internal sealed class PairJetParityTests
{
    [Test]
    public async Task Should_match_the_unprepared_derivatives_for_repeated_hull_probes()
    {
        BSplineCurve[] curves =
        [
            new(1, [new(0, 1, 0), new(2, 0, 1)], [0, 0, 1, 1]),
            new(1, [new(0, 1, 0), new(2, 0, 1)], [0, 0, 1, 1], [1, 2]),
            new(2, [new(1, 0, 0), new(1, 1, 0), new(0, 1, 0)], [0, 0, 0, 1, 1, 1], [1, Math.Sqrt(.5), 1]),
            new(3, [new(1e12, 0, 2), new(1e12 + 2, 1, 2), new(1e12, 2, 2), new(1e12, 0, 2)],
                [0, 0, 0, 0, 1, 1, 1, 1]),
            new(2, [new(0, 0, 0), new(1, 2, 0), new(2, 2, 0), new(3, 1, 1)], [0, 0, 0, .5, 1, 1, 1]),
        ];
        var derivatives = new Vector3d[2];
        foreach (var curve in curves)
        {
            var evaluator = new BSplineCurve.PairJetEvaluator(curve);
            foreach (var t in new[] { 1, .5, 0, .125, .5, Math.BitDecrement(1d), double.Epsilon })
            {
                var point = curve.EvaluateDerivatives(t, derivatives, t == 1 ? SplineKnotSide.Left : SplineKnotSide.Right);
                var actual = evaluator.Evaluate(t);
                await Assert.That(actual.Position).IsEqualTo(point);
                await Assert.That(actual.FirstDerivative).IsEqualTo(derivatives[0]);
                await Assert.That(actual.SecondDerivative).IsEqualTo(derivatives[1]);
            }
        }
    }
}
