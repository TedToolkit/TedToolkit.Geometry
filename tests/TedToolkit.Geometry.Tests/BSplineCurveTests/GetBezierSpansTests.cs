namespace TedToolkit.Geometry.Tests;

internal sealed class GetBezierSpansTests
{
    /// <summary>Matches the native rational and discontinuous control nets and their one-sided evaluations.</summary>
    [Test]
    [Arguments("rational")]
    [Arguments("jump")]
    public async Task Should_keep_the_authored_parameters_and_both_sides_of_a_knot(string name)
    {
        var source = name == "rational" ? Rational() : BSplineCurve.FromControlNet(1,
            [default, new(1, 0, 0), new(5, 0, 0), new(7, 1, 0)], [0, 0, .5, .5, 1, 1]);
        var spans = source.GetBezierSpans();
        var native = (await BezierSpanReference.Read())[name];

        await BezierSpanReference.Check(spans, native);
        await CheckQueries(source, spans);
        if (name == "jump")
        {
            var fitted = source.CreateCubicBezierSpans([0, .5, 1]);
            await Assert.That(fitted[0].ControlPoints[^1]).IsEqualTo(new Point3d(1, 0, 0));
            await Assert.That(fitted[1].ControlPoints[0]).IsEqualTo(new Point3d(5, 0, 0));
        }
    }

    /// <summary>Clamps an interior window while retaining every nonzero knot span in the window.</summary>
    [Test]
    public async Task Should_preserve_values_and_derivatives_on_a_clipped_rational_window()
    {
        var source = Rational();
        var pieces = source.GetBezierSpans(new(.1, .8));
        await Assert.That(pieces.Length).IsEqualTo(2);
        await Assert.That(pieces[0].DomainStart).IsEqualTo(.1);
        await Assert.That(pieces[0].DomainEnd).IsEqualTo(.4);
        await Assert.That(pieces[1].DomainStart).IsEqualTo(.4);
        await Assert.That(pieces[1].DomainEnd).IsEqualTo(.8);
        await CheckQueries(source, pieces);
        Func<BSplineCurve[]> outside = () => source.GetBezierSpans(new(-1, .8));
        await Assert.That(outside).Throws<ArgumentOutOfRangeException>();
    }

    private static BSplineCurve Rational() =>
        new(2, [default, new(1, 2, 0), new(3, 4, 0), new(5, 0, 1)], [0, 0, 0, .4, 1, 1, 1], [1, .5, 2, .75]);

    private static async Task CheckQueries(BSplineCurve source, BSplineCurve[] spans)
    {
        foreach (var span in spans)
        {
            await Assert.That(span.IsClamped).IsTrue();
            for (var i = 0; i <= 8; i++)
            {
                var parameter = double.Lerp(span.DomainStart, span.DomainEnd, i / 8d);
                var side = i == 8 ? SplineKnotSide.Left : SplineKnotSide.Right;
                var expected = source.EvaluateJet(parameter, side);
                var actual = span.EvaluateJet(parameter, side);
                await Assert.That(actual.Position.OffsetFrom(expected.Position).Length).IsLessThan(1e-12);
                await Assert.That(actual.FirstDerivative.Subtract(expected.FirstDerivative).Length).IsLessThan(1e-10);
            }
        }
    }
}
