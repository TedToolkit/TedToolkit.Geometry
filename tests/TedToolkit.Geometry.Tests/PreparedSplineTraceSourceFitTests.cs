namespace TedToolkit.Geometry.Tests;

internal sealed class PreparedSplineTraceSourceFitTests
{
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_reject_a_nominally_fitted_line_whose_original_homogeneous_lift_disagrees(bool clipped)
    {
        // The adjacent numerators have the same binary64 Cartesian projection.
        // This is the same collision as the pinned non_injective_hom_roundtrip witness,
        // scaled by an exact power of two and used with opposite signs.
        const double weight = .174;
        const double q = .17433984374999997 * 1_125_899_906_842_624d;
        var next = Math.BitIncrement(q);
        var source = new HomogeneousBSplineSurface(1, 1,
            [new(new(0, 0, q), weight), new(new(0, weight, q), weight),
                new(new(weight, 0, -next), weight), new(new(weight, weight, -next), weight)],
            [0, 0, 1, 1], [0, 0, 1, 1]);
        await Assert.That(source.ControlPoints[0].Numerator.Z / source.ControlPoints[0].Weight)
            .IsEqualTo(-source.ControlPoints[2].Numerator.Z / source.ControlPoints[2].Weight);
        var v0 = clipped ? .25 : 0;
        var v1 = clipped ? .75 : 1;
        var chart = SurfaceIntersections.PrepareHomogeneousSplineIntersectionPatch(source, new(0, v0, 1, v1));
        var nominal = chart.Surface;
        const double tolerance = 1e-4;
        var a = MakeSample(v0);
        var b = MakeSample(v1);
        var gap = Math.Max(a.Point.OffsetFrom(chart.EvaluateIntersectionSource(a.FirstParameters)).Length,
            b.Point.OffsetFrom(chart.EvaluateIntersectionSource(b.FirstParameters)).Length);
        await Assert.That(gap).IsGreaterThan(tolerance);

        // The direct fitter on a Cartesian net knows only that net, whereas the prepared
        // overload must measure the same samples on the original input surfaces.
        await Assert.That(SurfaceIntersections.TryFitSplineTrace(nominal, nominal, [a, b],
            tolerance, out var nominalFit)).IsTrue();
        await Assert.That(nominalFit!.MaximumSampledDeviation).IsLessThanOrEqualTo(tolerance);
        await Assert.That(SurfaceIntersections.TryFitSplineTracePieces(chart, chart, [a, b],
            tolerance, out var pieces)).IsFalse();
        await Assert.That(pieces).IsEmpty();

        SurfaceIntersectionSample MakeSample(double v)
        {
            var uv = new Point2d(.5, v);
            return new(nominal.Evaluate(uv.X, uv.Y), uv, uv);
        }
    }

    [Test]
    public async Task Should_measure_a_consistent_fit_on_the_original_clipped_charts()
    {
        // An affine homogeneous patch with an unambiguously representable working rectangle.
        var source = new HomogeneousBSplineSurface(1, 1, [new(new(0, 0, 0), 2), new(new(0, 2, 0), 2),
            new(new(2, 0, 0), 2), new(new(2, 2, 0), 2)], [0, 0, 1, 1], [0, 0, 1, 1]);
        var chart = SurfaceIntersections.PrepareHomogeneousSplineIntersectionPatch(source, new(.25, .25, .75, .75));
        SurfaceIntersectionSample[] samples = [new(new(.5, .25, 0), new(.5, .25), new(.5, .25)),
            new(new(.5, .75, 0), new(.5, .75), new(.5, .75))];
        const double tolerance = 1e-8;
        await Assert.That(SurfaceIntersections.TryFitSplineTracePieces(chart, chart, samples,
            tolerance, out var pieces)).IsTrue();
        await Assert.That(pieces.Length).IsEqualTo(1);
        var fit = pieces[0];
        await Assert.That(fit.MaximumSampledDeviation).IsLessThanOrEqualTo(tolerance);
        var clock = new ParameterInterval(fit.Curve.DomainStart, fit.Curve.DomainEnd);
        for (var i = 0; i <= 4; i++)
        {
            var t = clock.Evaluate(i / 4d);
            var uv = fit.FirstParameters.Evaluate(t);
            var st = fit.SecondParameters.Evaluate(t);
            var point = fit.Curve.Evaluate(t);
            await Assert.That(point.OffsetFrom(source.Evaluate(uv.X, uv.Y)).Length).IsLessThanOrEqualTo(tolerance);
            await Assert.That(point.OffsetFrom(source.Evaluate(st.X, st.Y)).Length).IsLessThanOrEqualTo(tolerance);
        }
    }
}
