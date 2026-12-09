namespace TedToolkit.Geometry.Tests;

internal sealed class RefitWithinTests
{
    [Test]
    [Arguments(false, false)]
    [Arguments(true, false)]
    [Arguments(false, true)]
    [Arguments(true, true)]
    public async Task Should_reproduce_the_native_single_span_cubic_with_or_without_end_directions(bool holdStart, bool holdEnd)
    {
        var source = new BSplineCurve(3, [default, new(1, 3, 0), new(4, 3, 1), new(5, 0, 0)], [2, 2, 2, 2, 5, 5, 5, 5]);
        Vector3d start = new(1, 3, 0), end = new(1, -3, -1);
        var result = source.RefitWithin(1e-9, 64, startDirection: holdStart ? start : null, endDirection: holdEnd ? end : null);

        await Assert.That(result.FitCount).IsEqualTo(1);
        await Assert.That(result.Curve.Knots.SequenceEqual(source.Knots)).IsTrue();
        await Assert.That(result.DeviationBound).IsLessThanOrEqualTo(1e-9);
        await Assert.That(result.EndsHeld).IsTrue();
        await Assert.That(result.StartReach.HasValue).IsEqualTo(holdStart);
        await Assert.That(result.EndReach.HasValue).IsEqualTo(holdEnd);
        if (holdStart)
            await Assert.That(result.StartReach.GetValueOrDefault()).IsEqualTo(start.Length).Within(1e-9);
        if (holdEnd)
            await Assert.That(result.EndReach.GetValueOrDefault()).IsEqualTo(end.Length).Within(1e-9);
        await CheckSamples(source, result);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_keep_every_looser_knot_when_the_deviation_target_is_tightened(bool holdEnds)
    {
        var source = NativeArcSpline();
        Vector3d? start = holdEnds ? source.EvaluateJet(source.DomainStart).FirstDerivative : null;
        Vector3d? end = holdEnds ? source.EvaluateJet(source.DomainEnd, SplineKnotSide.Left).FirstDerivative : null;
        var loose = source.RefitWithin(1e-2, 256, startDirection: start, endDirection: end);
        var tight = source.RefitWithin(1e-4, 256, startDirection: start, endDirection: end);

        await Assert.That(loose.DeviationBound).IsLessThanOrEqualTo(1e-2);
        await Assert.That(tight.DeviationBound).IsLessThanOrEqualTo(1e-4);
        await Assert.That(tight.FitCount).IsGreaterThan(loose.FitCount);
        await Assert.That(loose.Curve.Knots.ToArray().All(knot => tight.Curve.Knots.Contains(knot))).IsTrue();
        await Assert.That(tight.EndsHeld).IsTrue();
        await CheckSamples(source, tight);
    }

    [Test]
    public async Task Should_report_the_achieved_bound_when_control_budget_or_roundoff_stops_the_search()
    {
        var source = NativeArcSpline();
        var budget = source.RefitWithin(1e-6, 4);
        var roundoff = source.RefitWithin(double.Epsilon, 32);

        await Assert.That(budget.Curve.ControlPoints.Length).IsEqualTo(4);
        await Assert.That(budget.FitCount).IsEqualTo(1);
        await Assert.That(budget.DeviationBound).IsGreaterThan(1e-6);
        await Assert.That(roundoff.FitCount).IsEqualTo(1);
        await Assert.That(roundoff.DeviationBound).IsGreaterThan(double.Epsilon);
        await CheckSamples(source, budget);
    }

    [Test]
    public async Task Should_start_a_quadratic_with_two_held_ends_in_two_spans_and_reject_unsupported_inputs()
    {
        var source = NativeArcSpline();
        var start = source.EvaluateJet(source.DomainStart).FirstDerivative;
        var end = source.EvaluateJet(source.DomainEnd, SplineKnotSide.Left).FirstDerivative;
        var quadratic = source.RefitWithin(1, 4, degree: 2, startDirection: start, endDirection: end);

        await Assert.That(quadratic.Curve.Degree).IsEqualTo(2);
        await Assert.That(quadratic.Curve.Knots.Contains(.5)).IsTrue();
        await Assert.That(quadratic.EndsHeld).IsTrue();
        await Assert.That(() => source.RefitWithin(1, 3, degree: 2, startDirection: start, endDirection: end))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => source.RefitWithin(1e-4, 16, startDirection: start.Scale(-1))).Throws<ArgumentException>();
        await Assert.That(() => source.RefitWithin(1e-4, 16, cancellationToken: new(true))).Throws<OperationCanceledException>();
        await Assert.That(() => new Circle3d(Frame3d.Identity, 1).ToBSplineCurve().RefitWithin(1e-4, 16)).Throws<ArgumentException>();
    }

    /// <summary>Verifies that a finite knot interval can seed a quadratic fit when adding its bounds would overflow.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_start_a_quadratic_refit_on_large_finite_knot_domains(bool negative)
    {
        var scale = Math.ScaleB(1d, 1023);
        var start = negative ? -1.25 * scale : scale;
        var end = negative ? -scale : 1.25 * scale;
        var middle = (negative ? -1.125 : 1.125) * scale;
        var source = new BSplineCurve(2, [default, new(1, 0, 0), new(2, 1, 0)], [start, start, start, end, end, end]);

        var result = source.RefitWithin(1e-9, 4, degree: 2, startDirection: new(1, 0, 0), endDirection: new(1, 1, 0));

        await Assert.That(result.FitCount).IsEqualTo(1);
        await Assert.That((result.Curve.DomainStart, result.Curve.Knots[3], result.Curve.DomainEnd)).IsEqualTo((start, middle, end));
        await Assert.That(result.EndsHeld).IsTrue();
        await Assert.That(result.DeviationBound).IsLessThanOrEqualTo(1e-9);
        await Assert.That(result.Curve.Evaluate(middle).OffsetFrom(new(1, .25, 0)).Length).IsLessThan(1e-12);
        await CheckSamples(source, result);
    }

    private static BSplineCurve NativeArcSpline() => BSplineCurve.Interpolate(Enumerable.Range(0, 31).Select(i =>
    {
        var (sine, cosine) = Math.SinCos(2 * i / 30d);
        return new Point3d(10 * cosine, 10 * sine, 0);
    }).ToArray());

    private static async Task CheckSamples(BSplineCurve source, SplineRefitWithinResult result)
    {
        var curve = result.Curve;
        await Assert.That(curve.Evaluate(curve.DomainStart)).IsEqualTo(source.Evaluate(source.DomainStart));
        await Assert.That(curve.Evaluate(curve.DomainEnd, SplineKnotSide.Left))
            .IsEqualTo(source.Evaluate(source.DomainEnd, SplineKnotSide.Left));
        var sites = curve.Knots.ToArray().Distinct().ToArray();
        var maximum = 0d;
        for (var i = 1; i < sites.Length; i++)
            for (var step = 1; step < 8; step++)
            {
                var parameter = double.Lerp(sites[i - 1], sites[i], step / 8d);
                maximum = Math.Max(maximum, curve.Evaluate(parameter).OffsetFrom(source.Evaluate(parameter)).Length);
            }
        await Assert.That(maximum).IsLessThanOrEqualTo(result.DeviationBound);
    }
}
