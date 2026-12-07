namespace TedToolkit.Geometry.Tests;

internal sealed class MonotoneCubicInterpolationTests
{
    [Test]
    [Arguments("ordinary", 1d, 1d)]
    [Arguments("speed", .25, 2.5)]
    [Arguments("tiny", 1e-22, 1e-25)]
    [Arguments("two", 3d, 3d)]
    public async Task Should_match_native_values_and_derivatives_with_independent_end_factors(string kind, double start, double end)
    {
        var native = await SplineSpaceTests.ReadNative();
        var fit = kind == "two" ? new MonotoneCubicInterpolation([0, 1], [1, 4], start, end)
            : new MonotoneCubicInterpolation([0, .3, .7, 1], [0, .1, .85, 1], start, end);
        double[] parameters = [-1, 0, .1, .3, .5, .7, .9, 1, 2];
        var observations = parameters.SelectMany(t => Components(fit.Evaluate(t))).ToArray();
        await SplineSpaceTests.Match(observations, native[$"monotone-{kind}"], kind);
        var slope0 = fit.Evaluate(0).FirstDerivative;
        var slope1 = fit.Evaluate(1).FirstDerivative;
        await Assert.That(slope0 / start).IsEqualTo(kind == "two" ? 3 : .1 / .3).Within(1e-12);
        await Assert.That(slope1 / end).IsEqualTo(kind == "two" ? 3 : .15 / .3).Within(1e-12);
        await Assert.That(Enumerable.Range(0, 257).All(i => fit.Evaluate(i / 256d).FirstDerivative >= -1e-12)).IsTrue();
        if (kind == "two")
            await Assert.That(Math.Abs(fit.Evaluate(.5).FirstDerivative)).IsLessThan(1e-12);
    }

    [Test]
    public async Task Should_preserve_the_inner_node_limits_and_refuse_invalid_or_overflowing_input()
    {
        double[] x = [0, .3, .7, 1], y = [0, .1, .85, 1];
        var ordinary = new MonotoneCubicInterpolation(x, y);
        var altered = new MonotoneCubicInterpolation(x, y, .25, 2.5);
        foreach (var knot in new[] { .3, .7 })
        foreach (var t in new[] { Math.BitDecrement(knot), knot, Math.BitIncrement(knot) })
            await SplineSpaceTests.Match(Components(altered.Evaluate(t)), Components(ordinary.Evaluate(t)), "inner node limit");
        var line = new MonotoneCubicInterpolation([0, 2], [3, 9]);
        await SplineSpaceTests.Match(Components(line.Evaluate(.5)), [4.5, 3, 0], "two-point line");
        await Assert.That(Components(line.Evaluate(double.NaN)).All(double.IsNaN)).IsTrue();
        var native = await SplineSpaceTests.ReadNative();
        await Assert.That(native["monotone-refusals"].All(x => x == 1)).IsTrue();
        await Assert.That(() => new MonotoneCubicInterpolation([0, 0], [0, 1])).Throws<ArgumentException>();
        await Assert.That(() => new MonotoneCubicInterpolation([0, 1], [0, 1], 0)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => new MonotoneCubicInterpolation([0, 1], [0, 1e308], 3)).Throws<ArithmeticException>();
    }

    private static double[] Components((double Value, double FirstDerivative, double SecondDerivative) jet) =>
        [jet.Value, jet.FirstDerivative, jet.SecondDerivative];
}
