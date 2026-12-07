namespace TedToolkit.Geometry.Tests;

internal sealed class LocalBasisPlanTests
{
    [Test]
    [Arguments("degree-zero-left", 1d, SplineKnotSide.Left)]
    [Arguments("degree-zero-right", 1d, SplineKnotSide.Right)]
    [Arguments("repeat-left", .25, SplineKnotSide.Left)]
    [Arguments("repeat-right", .25, SplineKnotSide.Right)]
    [Arguments("outside", 4.01, SplineKnotSide.Right)]
    [Arguments("collapsed", 4d, SplineKnotSide.Right)]
    [Arguments("interior", .3, SplineKnotSide.Right)]
    public async Task Should_match_the_single_local_basis_for_each_side_of_its_knots(string key, double parameter, SplineKnotSide side)
    {
        double[] knots = key switch
        {
            "degree-zero-left" or "degree-zero-right" => [0, 1],
            "repeat-left" or "repeat-right" => [0, .25, .25, 1, 1],
            "collapsed" => [4, 4, 4, 4],
            _ => [-2, -1, -.2, 1, 4],
        };
        var reference = (await LoftCircleMatchingTests.ReadNative())[$"plan-basis-{key}"];
        var actual = new double[reference.Length];
        SplineKnots.EvaluateLocalBasisDerivatives(knots, parameter, actual, side);
        for (var i = 0; i < actual.Length; i++)
            await Assert.That(actual[i]).IsEqualTo(reference[i]).Within(2e-12);
    }

    [Test]
    [Arguments("active", .6, SplineKnotSide.Right)]
    [Arguments("active-end", 1.5, SplineKnotSide.Left)]
    public async Task Should_match_the_plan_active_basis_and_find_the_same_jets_from_the_local_knots(string key, double parameter,
        SplineKnotSide side)
    {
        double[] knots = [-1, -1, -1, -.25, .6, .6, 1.5, 1.5, 1.5];
        var reference = (await LoftCircleMatchingTests.ReadNative())[$"plan-basis-{key}"];
        var actual = new double[15];
        var first = SplineKnots.EvaluateBasisDerivatives(knots, 2, parameter, actual, side);
        await Assert.That(first).IsEqualTo((int)reference[0]);
        for (var i = 0; i < actual.Length; i++)
            await Assert.That(actual[i]).IsEqualTo(reference[i + 1]).Within(2e-12);
        var local = new double[5];
        for (var i = 0; i < 3; i++)
        {
            SplineKnots.EvaluateLocalBasisDerivatives(knots.AsSpan(first + i, 4), parameter, local, side);
            for (var order = 0; order < local.Length; order++)
                await Assert.That(local[order]).IsEqualTo(actual[3 * order + i]).Within(2e-12);
        }
        await Assert.That(actual[0] + actual[1] + actual[2]).IsEqualTo(1d).Within(2e-14);
        await Assert.That(actual[3] + actual[4] + actual[5]).IsEqualTo(0d).Within(2e-14);
    }

    [Test]
    public async Task Should_handle_nonrepresentable_knot_widths_and_reject_invalid_storage()
    {
        var derivatives = new double[4];
        SplineKnots.EvaluateLocalBasisDerivatives([-1e308, -1e308, 1e308], 0, derivatives);
        await Assert.That(derivatives[0]).IsEqualTo(.5);
        await Assert.That(derivatives[1]).IsEqualTo(-5e-309).Within(1e-320);
        await Assert.That(derivatives[2]).IsEqualTo(0d);
        var aliases = new[] { 0d, 0d, 1d };
        await Assert.That(() => SplineKnots.EvaluateLocalBasisDerivatives(aliases, .5, aliases)).Throws<ArgumentException>();
        await Assert.That(() => SplineKnots.EvaluateLocalBasisDerivatives([1, 0], .5, derivatives)).Throws<ArgumentException>();
        await Assert.That(() => SplineKnots.EvaluateLocalBasisDerivatives([0, 1], double.NaN, derivatives))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => SplineKnots.EvaluateLocalBasisDerivatives([0, 0, double.Epsilon], 0, derivatives))
            .Throws<ArithmeticException>();
    }
}
