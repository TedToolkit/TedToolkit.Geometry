namespace TedToolkit.Geometry.Tests;

internal sealed class TangentLoftRunTests
{
    [Test]
    public async Task Should_match_joint_velocity_ratios_between_sections_with_different_proportions()
    {
        LoftRunSection[] sections = [StraightPair(4, 0), StraightPair(2, 4)];
        var asGiven = LoftSectionMatching.PrepareRuns(sections, closed: false);
        var matched = LoftSectionMatching.PrepareRuns(sections, closed: false, matchTangentJoints: true);

        await Assert.That(SpeedRatio(asGiven[0][0].Curve, asGiven[0][1].Curve)).IsEqualTo(1.5).Within(1e-12);
        for (var i = 0; i < matched.Length; i++)
        {
            var left = matched[i][0].Curve;
            var right = matched[i][1].Curve;
            await Assert.That(SpeedRatio(left, right)).IsEqualTo(3).Within(1e-12);
            await Assert.That(left.Degree).IsEqualTo(2);
            await Assert.That(left.Evaluate(0)).IsEqualTo(asGiven[i][0].Curve.Evaluate(0));
            await Assert.That(left.Evaluate(1)).IsEqualTo(asGiven[i][0].Curve.Evaluate(1));
            await Assert.That(matched[i][0].UnchangedPiece).IsNull();
            await Assert.That(matched[i][1].UnchangedPiece).IsEqualTo(1);
        }
    }

    [Test]
    public async Task Should_flatten_a_rational_weight_jump_without_changing_the_curves_trace()
    {
        const double w = .7071067811865475244;
        var a = new BSplineCurve(2, [new(2, 0, 0), new(2, 2, 0), new(0, 2, 0)], [0, 0, 0, 1, 1, 1], [1, w, 1]);
        var b = new BSplineCurve(2, [new(0, 2, 0), new(-2, 2, 0), new(-2, 0, 0)], [0, 0, 0, 1, 1, 1], [1, w, 1]);
        LoftRunSection[] sections = [new([a, b], [false, true]), new([Line(new(2, 0, 4), new(-2, 0, 4))])];
        var matched = LoftSectionMatching.PrepareRuns(sections, closed: false, matchTangentJoints: true);
        var curve = matched[0][0].Curve;
        await Assert.That(curve.Degree).IsEqualTo(4);
        var before = curve.GetBezierSpans(new(0, .5))[^1];
        var after = curve.GetBezierSpans(new(.5, 1))[0];
        await Assert.That(before.Weights[^2] / before.Weights[^1]).IsEqualTo(1).Within(1e-12);
        await Assert.That(after.Weights[1] / after.Weights[0]).IsEqualTo(1).Within(1e-12);
        foreach (var u in new[] { 0d, .125, .25, .5, .75, .875, 1 })
            await Assert.That(curve.Evaluate(u).OffsetFrom(default).Length).IsEqualTo(2).Within(1e-11);
    }

    [Test]
    public async Task Should_keep_the_original_joint_if_recomposition_of_a_weighted_piece_is_refused()
    {
        static LoftRunSection WithConic(double length, double weight, double z) =>
            new([Line(new(-length, 0, z), new(0, 0, z)),
                new(2, [new(0, 0, z), new(1, 0, z), new(1, 1, z)], [0, 0, 0, 1, 1, 1], [1, weight, 1])]);
        LoftRunSection[] sections = [WithConic(2, 10, 0), WithConic(.25, 1, 3)];
        var result = LoftSectionMatching.PrepareRuns(sections, closed: false, matchTangentJoints: true);

        await Assert.That(SpeedRatio(result[0][0].Curve, result[0][1].Curve)).IsEqualTo(10).Within(1e-12);
        await Assert.That(SpeedRatio(result[1][0].Curve, result[1][1].Curve)).IsEqualTo(8).Within(1e-12);
        for (var i = 0; i < result.Length; i++)
        {
            await Assert.That(result[i][0].UnchangedPiece).IsEqualTo(0);
            await Assert.That(result[i][1].UnchangedPiece).IsEqualTo(1);
            await Assert.That(ReferenceEquals(sections[i].Pieces[1], result[i][1].Curve)).IsTrue();
        }
    }

    private static double SpeedRatio(BSplineCurve left, BSplineCurve right) =>
        right.EvaluateWithDerivative(0, SplineKnotSide.Right).Derivative.Length /
        left.EvaluateWithDerivative(1, SplineKnotSide.Left).Derivative.Length;

    private static LoftRunSection StraightPair(double firstLength, double z) =>
        new([Line(new(-firstLength, 0, z), new(0, 0, z)), Line(new(0, 0, z), new(6, 0, z))]);

    private static BSplineCurve Line(Point3d from, Point3d to) => new LineSegment3d(from, to).ToBSplineCurve();
}
