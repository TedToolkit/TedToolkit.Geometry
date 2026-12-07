namespace TedToolkit.Geometry.Tests;

internal sealed class AdvancedSplineBasisTests
{
    private static readonly double[] Knots = [0, 0, 0, 0, .3, .5, .5, .7, 1, 1, 1, 1];
    private static readonly double[] Sites = [0, .1, .3, .42, .5, .6, .99, 1];

    [Test]
    [Arguments("left", SplineKnotSide.Left)]
    [Arguments("right", SplineKnotSide.Right)]
    public async Task Should_match_pinned_derivative_rows_at_unordered_and_repeated_sites(string scenario, SplineKnotSide side)
    {
        const int degree = 3;
        const int order = 4;
        const int size = (degree + 1) * (order + 1);
        var lookup = new[] { 3, 0, 4, 4, 2, 7, 1, 5, 6 };
        var parameters = lookup.Select(index => Sites[index]).ToArray();
        var rows = new double[parameters.Length * size];
        Array.Fill(rows, double.NaN);
        var first = new int[parameters.Length];
        SplineKnots.EvaluateBasisDerivatives(Knots, degree, parameters, order, first, rows, side);

        var pinned = (await LoftCircleMatchingTests.ReadNative())["basis-batch-" + scenario];
        var single = new double[size];
        for (var i = 0; i < parameters.Length; i++)
        {
            var offset = lookup[i] * (size + 1);
            await Assert.That(first[i]).IsEqualTo((int)pinned[offset]);
            await Assert.That(SplineKnots.EvaluateBasisDerivatives(Knots, degree, parameters[i], single, side)).IsEqualTo(first[i]);
            for (var j = 0; j < size; j++)
            {
                var expected = pinned[offset + j + 1];
                var actual = rows[i * size + j];
                await Assert.That(actual).IsEqualTo(expected).Within(2e-11 * Math.Max(1, Math.Abs(expected)));
                await Assert.That(actual).IsEqualTo(single[j]);
            }
            for (var k = 0; k <= order; k++)
                await Assert.That(rows.Skip(i * size + k * (degree + 1)).Take(degree + 1).Sum())
                    .IsEqualTo(k == 0 ? 1 : 0).Within(1e-9);
        }
    }

    [Test]
    public async Task Should_evaluate_degree_zero_and_both_limits_of_a_full_break()
    {
        double[] row = [double.NaN, double.NaN, double.NaN];
        await Assert.That(SplineKnots.EvaluateBasisDerivatives([0, 2, 4], 0, 2, row, SplineKnotSide.Left)).IsEqualTo(0);
        await Assert.That(row.SequenceEqual(new double[] { 1, 0, 0 })).IsTrue();
        await Assert.That(SplineKnots.EvaluateBasisDerivatives([0, 2, 4], 0, 2, row)).IsEqualTo(1);

        double[] fullBreak = [0, 0, .5, .5, 1, 1];
        var derivative = new double[4];
        await Assert.That(SplineKnots.EvaluateBasisDerivatives(fullBreak, 1, .5, derivative, SplineKnotSide.Left)).IsEqualTo(0);
        await Assert.That(derivative.SequenceEqual(new double[] { 0, 1, -2, 2 })).IsTrue();
        await Assert.That(SplineKnots.EvaluateBasisDerivatives(fullBreak, 1, .5, derivative)).IsEqualTo(2);
        await Assert.That(derivative.SequenceEqual(new double[] { 1, 0, -2, 2 })).IsTrue();
    }

    [Test]
    public async Task Should_validate_derivative_domain_and_buffer_before_evaluation()
    {
        SplineKnots.EvaluateBasisDerivatives(Knots, 3, [], 4, [], []);
        await Assert.That(() => SplineKnots.EvaluateBasisDerivatives(Knots, 3, [.4], int.MaxValue, new int[1], new double[8]))
            .Throws<ArgumentException>();
        await Assert.That(() => SplineKnots.EvaluateBasisDerivatives(Knots, 3, double.NaN, new double[4]))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => SplineKnots.EvaluateBasisDerivatives([0, 1], 3, 0, new double[4])).Throws<ArgumentException>();
        await Assert.That(() => SplineKnots.EvaluateBasisDerivatives(Knots, 3, .4, Knots.AsSpan(0, 4))).Throws<ArgumentException>();
        await Assert.That(() => SplineKnots.EvaluateBasisDerivatives([0, 0, 1e-310, 1e-310], 1, 0, new double[4]))
            .Throws<ArithmeticException>();
    }

    [Test]
    public async Task Should_plan_native_insertions_for_both_curves_without_modifying_the_input()
    {
        var pinned = await LoftCircleMatchingTests.ReadNative();
        double[] first = [0, 0, 0, .3, .5, .5, 1, 1, 1];
        double[] second = [0, 0, 0, .2, .5, .7, .7, 1, 1, 1];
        var plan = SplineKnots.PlanPairwiseCompatibility(first, second, 2);
        await Assert.That(plan.FirstInsertions.SequenceEqual(pinned["basis-plan-first"])).IsTrue();
        await Assert.That(plan.SecondInsertions.SequenceEqual(pinned["basis-plan-second"])).IsTrue();
        var a = SplineKnots.MergeInsertions(plan.FirstKnots, 2, plan.FirstInsertions);
        var b = SplineKnots.MergeInsertions(plan.SecondKnots, 2, plan.SecondInsertions);
        await Assert.That(a.SequenceEqual(b)).IsTrue();
        await Assert.That(first.SequenceEqual(plan.FirstKnots) && second.SequenceEqual(plan.SecondKnots)).IsTrue();

        double[] primary = [0, 0, 1, 2, 2];
        double[] secondary = [0, 0, .25, 1, 1];
        var scaled = SplineKnots.PlanPairwiseCompatibility(primary, secondary, 1);
        var result = scaled.SecondKnots.Concat(scaled.FirstInsertions).Concat(scaled.SecondInsertions);
        await Assert.That(result.SequenceEqual(pinned["basis-plan-rescaled"])).IsTrue();
        await Assert.That(secondary[2]).IsEqualTo(.25);
        await Assert.That(secondary[^1]).IsEqualTo(1);
    }

    [Test]
    public async Task Should_add_a_copy_at_the_receiving_value_when_nearby_groups_align()
    {
        var pinned = (await LoftCircleMatchingTests.ReadNative())["basis-plan-near"];
        const double other = .5 + 5e-13;
        var plan = SplineKnots.PlanPairwiseCompatibility([0, 0, 0, .5, 1, 1, 1], [0, 0, 0, other, other, 1, 1, 1], 2);
        await Assert.That(pinned.Single()).IsEqualTo(other);
        await Assert.That(plan.FirstInsertions.Single()).IsEqualTo(.5);
        await Assert.That(plan.SecondInsertions.Length).IsEqualTo(0);
        var merged = SplineKnots.MergeInsertions(plan.FirstKnots, 2, plan.FirstInsertions);
        await Assert.That(merged.Count(x => x == .5)).IsEqualTo(2);
    }

    [Test]
    public async Task Should_merge_and_increase_interior_multiplicities_as_in_pinned_rust()
    {
        var pinned = await LoftCircleMatchingTests.ReadNative();
        double[] original = [0, 0, 0, .5, 1, 1, 1];
        double[] insertions = [.25, .5, .75];
        var merged = SplineKnots.MergeInsertions(original, 2, insertions);
        await Assert.That(merged.SequenceEqual(pinned["basis-merge"])).IsTrue();
        var curve = new BSplineCurve(2, [default, new(1, 2, 0), new(3, 0, 1), new(4, 1, 2)], original);
        await Assert.That(curve.InsertKnots(insertions).Knots.SequenceEqual(merged)).IsTrue();

        double[] cubic = [0, 0, 0, 0, .3, .5, .5, 1, 1, 1, 1];
        var increase = SplineKnots.PlanMultiplicityIncrease(cubic, 3, 1);
        await Assert.That(increase.SequenceEqual(pinned["basis-increase"])).IsTrue();
        await Assert.That(SplineKnots.PlanMultiplicityIncrease([0, 0, 1, 1], 1, 5).Length).IsEqualTo(0);
        await Assert.That(pinned["basis-advanced-refusals"].All(x => x == 1)).IsTrue();
        await Assert.That(() => SplineKnots.MergeInsertions(original, 2, [0, .5])).Throws<ArgumentException>();
        await Assert.That(() => SplineKnots.MergeInsertions(original, 2, [.5, 1])).Throws<ArgumentException>();
        await Assert.That(() => SplineKnots.PlanMultiplicityIncrease(cubic, 3, 2)).Throws<ArgumentException>();
    }
}
