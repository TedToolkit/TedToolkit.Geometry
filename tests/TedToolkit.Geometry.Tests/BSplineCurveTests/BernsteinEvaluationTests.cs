namespace TedToolkit.Geometry.Tests;

internal sealed class BernsteinEvaluationTests
{
    [Test]
    public async Task Should_match_each_scalar_de_Casteljau_step_at_vector_boundaries()
    {
        var random = new Random(22144);
        var work = new double[129];
        foreach (var length in new[] { 1, 2, 4, 5, 8, 9, 17, 32, 43, 70, 129 })
        {
            var coefficients = new double[length];
            for (var i = 0; i < length; i++)
                coefficients[i] = Math.ScaleB(random.NextDouble() - .5, random.Next(-40, 40));

            foreach (var t in new[] { 0d, double.Epsilon, .125, .5, .713, Math.BitDecrement(1), 1d })
            {
                var scalar = (double[])coefficients.Clone();
                for (var order = length - 1; order > 0; order--)
                {
                    for (var i = 0; i < order; i++)
                        scalar[i] = Math.FusedMultiplyAdd(t, scalar[i + 1], (1 - t) * scalar[i]);
                }

                var actual = BSplineCurve.EvaluateBernstein(coefficients, t, work);
                await Assert.That(BitConverter.DoubleToInt64Bits(actual)).IsEqualTo(BitConverter.DoubleToInt64Bits(scalar[0]));
            }
        }
    }

    [Test]
    public async Task Should_recompute_the_witness_on_each_domain_and_honor_cancellation()
    {
        Point3d[] points = [new(0, 0, 0), new(1, 0, 0), new(2, 0, 0), new(3, 6, 0),
            new(4, 0, 0), new(5, 0, 0), new(6, 0, 0)];
        BSplineCurve Curve(double start) => new(6, points,
            [start, start, start, start, start, start, start, start + 1, start + 1, start + 1, start + 1,
                start + 1, start + 1, start + 1]);

        var curve = Curve(0);
        var first = curve.FindMinimumCurvatureRadius()!.Value;
        var shifted = Curve(2).FindMinimumCurvatureRadius()!.Value;
        // y = 120t³(1-t)³ has zero endpoint curvature and a central radius of 36/45.
        await Assert.That(first.Parameter).IsEqualTo(.5).Within(1e-12);
        await Assert.That(first.Radius).IsEqualTo(.8).Within(1e-12);
        await Assert.That(shifted.Parameter).IsEqualTo(2 + first.Parameter).Within(1e-12);
        await Assert.That(shifted.Radius).IsEqualTo(first.Radius).Within(1e-12);
        await Assert.That(() => curve.FindMinimumCurvatureRadius(cancellationToken: new CancellationToken(true)))
            .Throws<OperationCanceledException>();
    }
}
