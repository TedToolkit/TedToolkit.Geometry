namespace TedToolkit.Geometry.Tests.SurfaceIntersectionsTests;

internal sealed class IntersectCrossRuledSplineClockTests
{
    /// <summary>Keeps both ends regular when a crossed ruling profile has one stationary projected height.</summary>
    [Test]
    [Arguments(false, false)]
    [Arguments(true, false)]
    [Arguments(false, true)]
    [Arguments(true, true)]
    public async Task Should_preserve_a_regular_section_with_one_flat_profile_height(bool swapOperands, bool reverseProfile)
    {
        var (first, second) = MakePair();
        if (reverseProfile)
            first = first.ReverseU();
        if (swapOperands)
            (first, second) = (second, first);

        const double tolerance = 1e-6;
        var domain = new Bounds2d(0, 0, 1, 1);
        var intersection = SurfaceIntersections.IntersectSplines(first, domain, second, domain, tolerance);
        var section = intersection.Curves.ToArray().Single();
        var curve = section.Curve;
        var start = curve.Evaluate(curve.DomainStart);
        var end = curve.Evaluate(curve.DomainEnd, SplineKnotSide.Left);
        if (start.X > end.X)
            (start, end) = (end, start);
        await Assert.That(Distance(start, new(1, 0, 1))).IsLessThanOrEqualTo(1e-12);
        await Assert.That(Distance(end, new(2, 1, 2))).IsLessThanOrEqualTo(1e-12);
        await Assert.That(curve.FindFirstLowSpeed()).IsNull();
        await Assert.That(curve.FindSmallCurvatureRadius()).IsNull();
        await Assert.That(section.FirstLiftDeviationBound).IsLessThanOrEqualTo(tolerance);
        await Assert.That(section.SecondLiftDeviationBound).IsLessThanOrEqualTo(tolerance);

        foreach (var trace in new[] { curve, section.FirstParameters, section.SecondParameters })
        {
            var from = trace.EvaluateWithDerivative(trace.DomainStart, SplineKnotSide.Right).Derivative;
            var to = trace.EvaluateWithDerivative(trace.DomainEnd, SplineKnotSide.Left).Derivative;
            await Assert.That(Math.Min(from.Length, to.Length)).IsGreaterThan(.2);
        }
        for (var i = 0; i <= 8; i++)
        {
            var parameter = double.Lerp(curve.DomainStart, curve.DomainEnd, i / 8d);
            var point = curve.Evaluate(parameter);
            var u = point.X - 1;
            await Assert.That(Math.Abs(point.Y - u * u)).IsLessThanOrEqualTo(2 * tolerance);
            await Assert.That(Math.Abs(point.Z - (1 + point.Y * point.Y))).IsLessThanOrEqualTo(2 * tolerance);
            var a = section.FirstParameters.Evaluate(parameter);
            var b = section.SecondParameters.Evaluate(parameter);
            await Assert.That(Distance(point, first.Evaluate(a.X, a.Y))).IsLessThanOrEqualTo(tolerance);
            await Assert.That(Distance(point, second.Evaluate(b.X, b.Y))).IsLessThanOrEqualTo(tolerance);
        }
    }

    /// <summary>Preserves the existing section timing when a height cut is near a flat profile endpoint.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_preserve_height_timing_when_the_other_profile_clips_the_flat_end(bool swapOperands)
    {
        var clip = Math.ScaleB(1, -46);
        var (first, second) = MakePair(clip);
        if (swapOperands)
            (first, second) = (second, first);
        var domain = new Bounds2d(0, 0, 1, 1);
        var result = SurfaceIntersections.IntersectSplines(first, domain, second, domain);
        var section = result.Curves.ToArray().Single();
        var curve = section.Curve;
        var midpoint = curve.Evaluate(double.Lerp(curve.DomainStart, curve.DomainEnd, .5));

        // The existing projected-height timing puts y halfway through the height window.
        // Treating a snap to u=0 as a shared endpoint would instead give u=.5 and y=.25.
        await Assert.That(midpoint.Y).IsEqualTo((1 + clip) / 2).Within(2e-6);
        await Assert.That(section.FirstLiftDeviationBound).IsLessThanOrEqualTo(1e-6);
        await Assert.That(section.SecondLiftDeviationBound).IsLessThanOrEqualTo(1e-6);
    }

    private static (BSplineSurface First, BSplineSurface Second) MakePair(double clip = 0)
    {
        // The shared height is y. The first profile has y=u² but its x velocity is nonzero.
        var first = new BSplineSurface(2, 1,
            [new(1, 0, 0), new(1, 0, 3), new(1.5, 0, 0), new(1.5, 0, 3), new(2, 1, 0), new(2, 1, 3)],
            [0, 0, 0, 1, 1, 1], [0, 0, 1, 1]);
        var middle = (1 + clip) / 2;
        var second = new BSplineSurface(2, 1,
            [new(0, clip, 1), new(3, clip, 1), new(0, middle, 1), new(3, middle, 1), new(0, 1, 2), new(3, 1, 2)],
            [0, 0, 0, 1, 1, 1], [0, 0, 1, 1]);
        return (first, second);
    }

    private static double Distance(Point3d a, Point3d b) => a.OffsetFrom(b).Length;
}
