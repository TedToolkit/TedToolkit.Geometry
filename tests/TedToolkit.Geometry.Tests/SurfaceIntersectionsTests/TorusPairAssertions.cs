namespace TedToolkit.Geometry.Tests.SurfaceIntersectionsTests;

internal static class TorusPairAssertions
{
    internal static double SpatialGap(BSplineCurve curve, Point3d point)
    {
        const int samples = 24;
        var range = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
        var gap = double.PositiveInfinity;
        var near = 0;
        for (var i = 0; i <= samples; i++)
        {
            var distance = Gap(range.Evaluate(i / (double)samples));
            if (distance >= gap)
                continue;
            gap = distance;
            near = i;
        }
        var lower = range.Evaluate(Math.Max(near - 1, 0) / (double)samples);
        var upper = range.Evaluate(Math.Min(near + 1, samples) / (double)samples);
        for (var i = 0; i < 35; i++)
        {
            var a = lower + (upper - lower) / 3;
            var b = upper - (upper - lower) / 3;
            if (Gap(a) < Gap(b))
                upper = b;
            else
                lower = a;
        }
        return Math.Min(gap, Gap((lower + upper) / 2));

        double Gap(double parameter) => curve.Evaluate(parameter).OffsetFrom(point).Length;
    }

    internal static async Task CheckLifts(RadialSurfaceIntersection hit, double limit = 1e-6)
    {
        foreach (var sample in hit.Points.ToArray())
        {
            await Lift(hit.FirstSurface, sample.FirstParameters, sample.Point, limit);
            await Lift(hit.SecondSurface, sample.SecondParameters, sample.Point, limit);
        }
        foreach (var piece in hit.Curves.ToArray())
        {
            await Assert.That(piece.LiftDeviationBound).IsLessThanOrEqualTo(limit);
            var range = new ParameterInterval(piece.Curve.DomainStart, piece.Curve.DomainEnd);
            for (var i = 0; i <= 36; i++)
            {
                var t = range.Evaluate(i / 36d);
                var a = piece.FirstParameters.Evaluate(t);
                var b = piece.SecondParameters.Evaluate(t);
                var point = piece.Curve.Evaluate(t);
                await Lift(hit.FirstSurface, new(a.X, a.Y), point, piece.LiftDeviationBound);
                await Lift(hit.SecondSurface, new(b.X, b.Y), point, piece.LiftDeviationBound);
            }
        }

        static async Task Lift(SurfaceSplineForm form, Point2d uv, Point3d point, double tolerance)
        {
            await Assert.That(form.ModeledDomain.Contains(uv, 1e-12)).IsTrue();
            await Close(form.Spline.Evaluate(uv.X, uv.Y).OffsetFrom(point).Length, 0, tolerance + 1e-11);
        }
    }

    private static async Task Close(double actual, double expected, double tolerance) =>
        await Assert.That(Math.Abs(actual - expected)).IsLessThanOrEqualTo(tolerance);
}
