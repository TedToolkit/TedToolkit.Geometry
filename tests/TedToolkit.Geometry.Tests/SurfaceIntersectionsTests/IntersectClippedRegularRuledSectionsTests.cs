namespace TedToolkit.Geometry.Tests.SurfaceIntersectionsTests;

internal sealed class IntersectClippedRegularRuledSectionsTests
{
    private const double Tolerance = 1e-6;

    /// <summary>Fits a clipped transverse section with regular endpoint derivatives and paired trims on both supports.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_keep_the_height_derivative_when_both_clipped_ruling_profiles_are_regular(bool swapOperands)
    {
        const double low = .125;
        const double high = .875;
        var (first, second) = MakePair(low, high, swapOperands);
        var section = Intersect(first, second);
        var curve = section.Curve;
        var ascending = curve.Evaluate(curve.DomainStart).Y < curve.Evaluate(curve.DomainEnd, SplineKnotSide.Left).Y;
        var sign = ascending ? 1 : -1;
        var start = curve.Evaluate(Station(curve, 0, ascending));
        var end = curve.Evaluate(Station(curve, 1, ascending));
        await Assert.That(start.Y).IsEqualTo(low).Within(1e-12);
        await Assert.That(end.Y).IsEqualTo(high).Within(1e-12);
        await Assert.That(curve.FindFirstLowSpeed()).IsNull();
        await Assert.That(curve.FindSmallCurvatureRadius()).IsNull();
        await CheckLiftBounds(section);

        foreach (var fraction in new[] { 0d, 2e-5, 5e-5, .125, .25, .5, .75, .875, 1 - 5e-5, 1 - 2e-5, 1d })
        {
            var parameter = Station(curve, fraction, ascending);
            var side = parameter == curve.DomainEnd ? SplineKnotSide.Left : SplineKnotSide.Right;
            var (point, derivative) = curve.EvaluateWithDerivative(parameter, side);
            await Assert.That(sign * derivative.Y).IsGreaterThan((high - low) * .9);
            await Assert.That(point.Y).IsEqualTo(double.Lerp(low, high, fraction)).Within(Tolerance);
            var u = point.X - 1;
            var w = (point.Y - low) / (high - low);
            await Assert.That(point.Y).IsEqualTo(.5 * (u + u * u)).Within(2 * Tolerance);
            await Assert.That(point.Z).IsEqualTo(1 + w * w).Within(2 * Tolerance);
            var a = section.FirstParameters.Evaluate(parameter, side);
            var b = section.SecondParameters.Evaluate(parameter, side);
            await Assert.That(point.OffsetFrom(first.Evaluate(a.X, a.Y)).Length).IsLessThanOrEqualTo(Tolerance);
            await Assert.That(point.OffsetFrom(second.Evaluate(b.X, b.Y)).Length).IsLessThanOrEqualTo(Tolerance);
        }
    }

    /// <summary>Keeps the existing timing when the clip is inside the endpoint snap allowance.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_retain_the_existing_timing_at_unproved_near_domain_contacts(bool swapOperands)
    {
        var low = Math.ScaleB(1, -46);
        const double high = .875;
        var (first, second) = MakePair(low, high, swapOperands);
        var section = Intersect(first, second);
        var curve = section.Curve;
        var ascending = curve.Evaluate(curve.DomainStart).Y < curve.Evaluate(curve.DomainEnd, SplineKnotSide.Left).Y;
        var quarter = curve.Evaluate(Station(curve, .25, ascending));
        var eased = Math.Sin(Math.PI / 8);
        await Assert.That(quarter.Y).IsEqualTo(double.Lerp(low, high, eased * eased)).Within(2 * Tolerance);
        await CheckLiftBounds(section);
    }

    private static double Station(BSplineCurve curve, double fraction, bool ascending) =>
        double.Lerp(curve.DomainStart, curve.DomainEnd, ascending ? fraction : 1 - fraction);

    private static async Task CheckLiftBounds(SplineSurfaceIntersectionCurve section)
    {
        await Assert.That(section.FirstLiftDeviationBound).IsLessThanOrEqualTo(Tolerance);
        await Assert.That(section.SecondLiftDeviationBound).IsLessThanOrEqualTo(Tolerance);
    }

    private static SplineSurfaceIntersectionCurve Intersect(BSplineSurface first, BSplineSurface second)
    {
        var domain = new Bounds2d(0, 0, 1, 1);
        return SurfaceIntersections.IntersectSplines(first, domain, second, domain).Curves.ToArray().Single();
    }

    private static (BSplineSurface First, BSplineSurface Second) MakePair(double low, double high, bool swap)
    {
        // Opposite ruling directions leave y as the shared height. Its first profile is
        // y=(u+u²)/2 and its second profile is affine in y, so both slopes are positive.
        var first = new BSplineSurface(2, 1,
            [new(1, 0, 0), new(1, 0, 3), new(1.5, .25, 0), new(1.5, .25, 3), new(2, 1, 0), new(2, 1, 3)],
            [0, 0, 0, 1, 1, 1], [0, 0, 1, 1]);
        var middle = (low + high) / 2;
        var second = new BSplineSurface(2, 1,
            [new(0, low, 1), new(3, low, 1), new(0, middle, 1), new(3, middle, 1), new(0, high, 2), new(3, high, 2)],
            [0, 0, 0, 1, 1, 1], [0, 0, 1, 1]);
        return swap ? (second, first) : (first, second);
    }
}
