namespace TedToolkit.Geometry.Tests;

internal sealed class EndDerivativeApproximationTests
{
    private static readonly Vector3d[] Left = [new(0, 1.4, .11), new(-2, .25, .1)];
    private static readonly Vector3d[] Right = [new(-1.3, .2, -.05)];

    [Test]
    [Arguments("uniform", 8, SplineInterpolationParameterization.Uniform, 0, 0)]
    [Arguments("chord", 7, SplineInterpolationParameterization.ChordLength, 1, 1)]
    [Arguments("centripetal", 8, SplineInterpolationParameterization.Centripetal, 2, 1)]
    [Arguments("no-free", 4, SplineInterpolationParameterization.Uniform, 1, 1)]
    [Arguments("repeated", 7, SplineInterpolationParameterization.ChordLength, 1, 1)]
    public async Task Should_match_pinned_end_constrained_curve_fits(string scenario, int count,
        SplineInterpolationParameterization parameterization, int leftCount, int rightCount)
    {
        const int degree = 3;
        var points = CreatePoints();
        if (scenario == "repeated")
            points[5] = points[4];
        var fit = BSplineCurve.TryApproximatePointsWithEndDerivatives(points, count, out var result,
            degree, parameterization, Left.AsSpan(0, leftCount), Right.AsSpan(0, rightCount));
        await Assert.That(fit).IsTrue();
        var curve = result ?? throw new InvalidOperationException("A constrained spline fit was expected.");
        var pinned = (await LoftCircleMatchingTests.ReadNative())["end-fit-" + scenario];
        await Assert.That(curve.Degree).IsEqualTo(degree);
        await Assert.That(curve.ControlPoints.Length).IsEqualTo(count);
        await Assert.That(curve.Weights.IsEmpty).IsTrue();
        var index = 0;
        for (var i = 0; i < curve.Knots.Length; i++)
            await Assert.That(curve.Knots[i]).IsEqualTo(pinned[index++]).Within(1e-13);
        for (var i = 0; i < count; i++)
        {
            var expected = new Point3d(pinned[index], pinned[index + 1], pinned[index + 2]);
            await Assert.That(curve.ControlPoints[i].OffsetFrom(expected).Length).IsLessThan(1e-10);
            index += 3;
        }

        var jet = new Vector3d[2];
        foreach (var site in new[] { 0d, .17, .43, .8, 1 })
        {
            var point = curve.EvaluateDerivatives(site, jet);
            var expected = new Point3d(pinned[index], pinned[index + 1], pinned[index + 2]);
            await Assert.That(point.OffsetFrom(expected).Length).IsLessThan(1e-10);
            index += 3;
            foreach (var derivative in jet)
            {
                var vector = new Vector3d(pinned[index], pinned[index + 1], pinned[index + 2]);
                await Assert.That(derivative.Subtract(vector).Length).IsLessThan(1e-8);
                index += 3;
            }
        }

        await Assert.That(curve.EvaluateDerivatives(0, jet)).IsEqualTo(points[0]);
        for (var k = 0; k < leftCount; k++)
            await Assert.That(jet[k].Subtract(Left[k]).Length).IsLessThan(1e-10);
        await Assert.That(curve.EvaluateDerivatives(1, jet)).IsEqualTo(points[^1]);
        for (var k = 0; k < rightCount; k++)
            await Assert.That(jet[k].Subtract(Right[k]).Length).IsLessThan(1e-10);

        var gradients = ReadResidualGradients(curve, points, parameterization);
        for (var i = leftCount + 1; i < count - 1 - rightCount; i++)
            await Assert.That(gradients[i].Length).IsLessThan(1e-10);
    }

    [Test]
    public async Task Should_reproduce_a_constant_curve_and_refuse_incompatible_counts()
    {
        var point = new Point3d(2, -1, 3);
        var points = Enumerable.Repeat(point, 10).ToArray();
        var fitted = BSplineCurve.TryApproximatePointsWithEndDerivatives(points, 5, out var result,
            parameterization: SplineInterpolationParameterization.Uniform, startDerivatives: [default]);
        await Assert.That(fitted).IsTrue();
        await Assert.That(result!.Evaluate(.53).OffsetFrom(point).Length).IsLessThan(1e-14);
        var pinned = (await LoftCircleMatchingTests.ReadNative())["end-fit-refusals"];
        await Assert.That(pinned.All(value => value == 1)).IsTrue();
        await Assert.That(BSplineCurve.TryApproximatePointsWithEndDerivatives([], 4, out _)).IsFalse();
        await Assert.That(BSplineCurve.TryApproximatePointsWithEndDerivatives(points, 3, out _)).IsFalse();
        await Assert.That(BSplineCurve.TryApproximatePointsWithEndDerivatives(points, 4, out _,
            startDerivatives: Left, endDerivatives: Right)).IsFalse();
    }

    private static Point3d[] CreatePoints() => Enumerable.Range(0, 20).Select(i =>
    {
        var q = i / 19d;
        var t = 1.5 * (.4 * q + .6 * q * q);
        return new Point3d(Math.Cos(t), Math.Sin(t), .1 * t);
    }).ToArray();

    private static Vector3d[] ReadResidualGradients(BSplineCurve fit, Point3d[] points,
        SplineInterpolationParameterization parameterization)
    {
        var parameters = new double[points.Length];
        for (var i = 1; i < points.Length; i++)
        {
            var chord = points[i].OffsetFrom(points[i - 1]).Length;
            parameters[i] = parameters[i - 1] + (parameterization switch
            {
                SplineInterpolationParameterization.Uniform => 1,
                SplineInterpolationParameterization.Centripetal => Math.Sqrt(chord),
                _ => chord,
            });
        }

        var basis = new double[fit.Degree + 1];
        var gradients = new Vector3d[fit.ControlPoints.Length];
        for (var i = 1; i < points.Length - 1; i++)
        {
            var u = parameters[i] / parameters[^1];
            var residual = fit.Evaluate(u).OffsetFrom(points[i]);
            var first = SplineKnots.EvaluateBasisDerivatives(fit.Knots, fit.Degree, u, basis);
            for (var j = 0; j < basis.Length; j++)
                gradients[first + j] = gradients[first + j].Add(residual.Scale(basis[j]));
        }
        return gradients;
    }
}
