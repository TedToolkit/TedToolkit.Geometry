namespace TedToolkit.Geometry.Tests;

internal sealed class SplineSeparationSeriesTests
{
    private static readonly Bounds2d Chart = new(-2, 2, 3, 5);
    private static readonly Bounds2d Window = new(Chart.U.Evaluate(.47), Chart.V.Evaluate(.45),
        Chart.U.Evaluate(.55), Chart.V.Evaluate(.53));

    [Test]
    [Arguments("series-affine")]
    [Arguments("series-rational-source")]
    [Arguments("series-rational-target")]
    [Arguments("series-rational-both")]
    [Arguments("series-parallel")]
    public async Task Should_match_pinned_series_and_reproduce_directional_witnesses(string name)
    {
        var expected = (await SplineImplicitFieldTests.ReadObservations())[name];
        var (first, second, direction, seed, distance, order) = Prepare(name);
        var success = SurfaceIntersections.TryBuildSplineSeparationSeries(first, second, Window, direction,
            seed, distance, order, out var result);
        await Assert.That(success).IsEqualTo(expected[0] == 1);
        if (!success)
        {
            await Assert.That(result).IsNull();
            return;
        }

        var series = result!;
        await Assert.That(expected[1]).IsEqualTo(order);
        var u = series.SecondU;
        var v = series.SecondV;
        var gap = series.Distance;
        await Assert.That(u.Evaluate(.5, .5)).IsEqualTo(expected[2]).Within(2e-12);
        await Assert.That(v.Evaluate(.5, .5)).IsEqualTo(expected[3]).Within(2e-12);
        await Assert.That(gap.Evaluate(.5, .5)).IsEqualTo(expected[4]).Within(2e-12);
        var at = 5;
        foreach (var polynomial in new[] { u, v, gap })
        {
            await Assert.That(polynomial.DegreeU).IsEqualTo(order);
            await Assert.That(polynomial.DegreeV).IsEqualTo(order);
            foreach (var control in polynomial.Coefficients.ToArray())
                await Assert.That(control).IsEqualTo(expected[at++]).Within(2e-12);
        }
        await Assert.That(at).IsEqualTo(expected.Length);

        var target = new SplineIntersectionBezierPiece(second, false, false);
        if (!direction.TryNormalizeDirection(out var unit))
            throw new InvalidOperationException("The fixture direction could not be normalized.");
        foreach (var (s, t) in new[] { (0d, 1d), (.23, .73), (.63, .19), (.89, .95), (1d, 0d) })
        {
            var point = first.Evaluate(Window.U.Evaluate(s), Window.V.Evaluate(t));
            var parameters = new Point2d(Chart.U.Evaluate(u.Evaluate(s, t)), Chart.V.Evaluate(v.Evaluate(s, t)));
            var length = gap.Evaluate(s, t);
            await Assert.That(target.TryIntersectLineFromSeed(new(point, unit), out var hit, seed, distance)).IsTrue();
            await Assert.That(Math.Abs(hit.LineParameter - length)).IsLessThanOrEqualTo(2e-8);
            await Assert.That(parameters.OffsetFrom(hit.Parameters).Length).IsLessThanOrEqualTo(2e-8);
            var endpoint = second.Evaluate(parameters.X, parameters.Y);
            await Assert.That(point.Along(unit, length).OffsetFrom(endpoint).Length).IsLessThanOrEqualTo(2e-8);
        }
    }

    internal static (BSplineSurface First, BSplineSurface Second, Vector3d Direction, Point2d Seed, double Distance, int Order)
        Prepare(string name)
    {
        Point3d[] a = [new(-.4, .05, .37), new(-.1, .8, .22), new(.35, .15, .5), new(.65, .9, .35)];
        if (name is "series-affine" or "series-rational-source")
        {
            Point3d[] affine = [new(0, 0, -.15), new(.2, .9, -.4), new(1, .3, .1), new(1.2, 1.2, -.15)];
            var rational = name == "series-rational-source";
            return (Cell(1, a, rational ? [1, .75, 2, 1.2] : []), Cell(1, affine, []), new(0, 0, 1),
                Chart.Midpoint, 0, rational ? 6 : 3);
        }
        if (name == "series-parallel")
            return (Cell(1, a, []), Cell(1, [default, new(0, 1, 0), new(1, 0, 0), new(1, 1, 0)], []),
                new(1, 0, 0), Chart.Midpoint, 0, 6);
        Point3d[] b = [new(.35, .1, .05), new(.35, .1, .95), new(.45, .72, .12), new(.45, .72, 1.02)];
        Point3d[] round = [new(1, 0, 0), new(1, 0, 1), new(1, 1, 0), new(1, 1, 1), new(0, 1, 0), new(0, 1, 1)];
        var w = Math.Sqrt(.5);
        var both = name == "series-rational-both";
        return (Cell(1, b, both ? [.85, 1, 1.25, 1.1] : []), Cell(2, round, [1, 1, w, w, 1, 1]),
            both ? new(1, .2, .1) : new(1, 0, 0), new(Chart.U.Evaluate(.3), Chart.V.Midpoint), .6, 6);
    }

    private static BSplineSurface Cell(int degreeU, Point3d[] points, double[] weights) =>
        new(degreeU, 1, points,
            [.. Enumerable.Repeat(Chart.Min.X, degreeU + 1), .. Enumerable.Repeat(Chart.Max.X, degreeU + 1)],
            [Chart.Min.Y, Chart.Min.Y, Chart.Max.Y, Chart.Max.Y], weights);
}
