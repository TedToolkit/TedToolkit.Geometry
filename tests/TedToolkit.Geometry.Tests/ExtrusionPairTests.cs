namespace TedToolkit.Geometry.Tests;

internal sealed class ExtrusionPairTests
{
    [Test]
    [Arguments(0, 2, 0, SplineSectionKind.Crossing)]
    [Arguments(1, 2, 0, SplineSectionKind.Crossing)]
    [Arguments(2, 0, 2, SplineSectionKind.Crossing)]
    [Arguments(3, 0, 0, SplineSectionKind.Crossing)]
    [Arguments(4, 1, 0, SplineSectionKind.Tangent)]
    [Arguments(5, 0, 0, SplineSectionKind.Crossing)]
    [Arguments(6, 1, 0, SplineSectionKind.Crossing)]
    public async Task Should_clip_both_extrusions_and_lift_both_parameter_curves(int scenario, int curveCount,
        int pointCount, SplineSectionKind kind)
    {
        var native = (await CurvatureSampleReference.Read())[$"extrusion-pair-section-{scenario}"];
        var (first, firstDomain, second, secondDomain) = Fixture(scenario);
        var pair = SurfaceIntersections.IntersectExtrusions(first, firstDomain, second, secondDomain);
        var curves = pair.Section.Curves.ToArray();
        var points = pair.Section.Points.ToArray();
        await Assert.That(curves.Length).IsEqualTo(curveCount);
        await Assert.That(points.Length).IsEqualTo(pointCount);
        await Assert.That(pair.Section.Overlaps.Length).IsEqualTo(0);
        foreach (var curve in curves)
        {
            await Assert.That(curve.Kind).IsEqualTo(kind);
            await CheckCurve(curve, pair, first, second);
        }
        foreach (var point in points)
        {
            await CheckPoint(point.Point, point.FirstParameters, pair.First, first, 2e-9);
            await CheckPoint(point.Point, point.SecondParameters, pair.Second, second, 2e-9);
        }

        await CheckNative(scenario, native, curves, points);
        if (scenario <= 2)
        {
            var (lower, upper) = scenario switch { 0 => (.75, 2.5), 1 => (1d, 2.5), _ => (1d, 1d) };
            foreach (var y in new[] { -Math.Sqrt(3), Math.Sqrt(3) })
            {
                await Assert.That(Contains(new(1, y, lower), curves, points)).IsTrue();
                await Assert.That(Contains(new(1, y, upper), curves, points)).IsTrue();
                await Assert.That(Contains(new(1, y, lower - .01), curves, points)).IsFalse();
                await Assert.That(Contains(new(1, y, upper + .01), curves, points)).IsFalse();
            }
        }
        if (scenario == 4)
        {
            await Assert.That(Contains(new(2, 0, 0), curves, points)).IsTrue();
            await Assert.That(Contains(new(2, 0, 1), curves, points)).IsTrue();
        }
        if (scenario == 6)
        {
            await Assert.That(Contains(new(1, 0, 0), curves, points)).IsTrue();
            await Assert.That(Contains(new(1, 2, 0), curves, points)).IsTrue();
        }
    }

    [Test]
    public async Task Should_preserve_maps_when_reusing_transposed_extrusions_in_reverse_order()
    {
        var (first, firstDomain, second, secondDomain) = Fixture(1);
        var a = first.ToMappedSplineForm(firstDomain, swapAxes: true);
        var b = second.ToMappedSplineForm(secondDomain);
        var pair = SurfaceIntersections.IntersectExtrusions(b, a);
        var curves = pair.Section.Curves.ToArray();
        await Assert.That(ReferenceEquals(pair.First, b) && ReferenceEquals(pair.Second, a)).IsTrue();
        await Assert.That(curves.Length).IsEqualTo(2);
        foreach (var section in curves)
            await CheckCurve(section, pair, second, first);
        foreach (var y in new[] { -Math.Sqrt(3), Math.Sqrt(3) })
        {
            await Assert.That(Contains(new(1, y, 1), curves, [])).IsTrue();
            await Assert.That(Contains(new(1, y, 2.5), curves, [])).IsTrue();
        }
    }

    [Test]
    public async Task Should_keep_common_extrusion_bands_in_both_parameter_domains()
    {
        var extrusion = new LinearExtrusionSurface3d(new Circle3d(Frame3d.Identity, 2), new(0, 0, 1));
        var first = extrusion.ToMappedSplineForm(new(0, 0, Math.Tau, 3));
        var second = extrusion.ToMappedSplineForm(new(0, 1, Math.Tau, 4), swapAxes: true);
        var pair = SurfaceIntersections.IntersectExtrusions(first, second);
        var overlaps = pair.Section.Overlaps.ToArray();
        var curves = pair.Section.Curves.ToArray();
        await Assert.That(overlaps.Length).IsGreaterThan(0);
        await Assert.That(curves.Length).IsGreaterThan(0);
        foreach (var overlap in overlaps)
        {
            await Assert.That(overlap.FirstDomain.V).IsEqualTo(new ParameterInterval(1, 3));
            await Assert.That(overlap.SecondDomain.U).IsEqualTo(new ParameterInterval(1, 3));
        }
        foreach (var curve in curves)
        {
            await Assert.That(curve.Kind).IsEqualTo(SplineSectionKind.CoincidentBoundary);
            await CheckCurve(curve, pair, extrusion, extrusion);
        }
        await Assert.That(Contains(new(0, 2, 1), curves, [])).IsTrue();
        await Assert.That(Contains(new(0, 2, 3), curves, [])).IsTrue();
    }

    private static async Task CheckNative(int scenario, double[] native, SplineSurfaceIntersectionCurve[] curves,
        SurfaceIntersectionSample[] points)
    {
        await Assert.That(native[0] != 0).IsEqualTo(scenario == 6);
        var nativeCount = scenario switch { 4 => 2, 6 => 0, _ => curves.Length + points.Length };
        await Assert.That(native[1]).IsEqualTo(nativeCount);
        for (var i = 2; i < native.Length; i += 10)
        {
            await Assert.That(native[i]).IsEqualTo(scenario == 2 ? 1 : 2);
            for (var j = i + 1; j < i + 10; j += 3)
            {
                var point = new Point3d(native[j], native[j + 1], native[j + 2]);
                await Assert.That(Contains(point, curves, points)).IsTrue();
            }
        }
    }

    private static bool Contains(Point3d point, SplineSurfaceIntersectionCurve[] curves, SurfaceIntersectionSample[] points) =>
        points.Any(sample => sample.Point.OffsetFrom(point).Length <= 2e-6) ||
        curves.Any(section => section.Curve.SolvePoint(point, new(CurvePointQuery.Intersect, 2e-6)).Length != 0);

    private static async Task CheckCurve(SplineSurfaceIntersectionCurve curve, ExtrusionPairIntersection pair,
        LinearExtrusionSurface3d first, LinearExtrusionSurface3d second)
    {
        var interval = new ParameterInterval(curve.Curve.DomainStart, curve.Curve.DomainEnd);
        await Assert.That(curve.FirstParameters.DomainStart).IsEqualTo(interval.Min);
        await Assert.That(curve.FirstParameters.DomainEnd).IsEqualTo(interval.Max);
        await Assert.That(curve.SecondParameters.DomainStart).IsEqualTo(interval.Min);
        await Assert.That(curve.SecondParameters.DomainEnd).IsEqualTo(interval.Max);
        foreach (var fraction in new[] { 0d, .11, .37, .5, .79, 1d })
        {
            var t = interval.Evaluate(fraction);
            var point = curve.Curve.Evaluate(t);
            var firstUv = curve.FirstParameters.Evaluate(t);
            var secondUv = curve.SecondParameters.Evaluate(t);
            await CheckPoint(point, new(firstUv.X, firstUv.Y), pair.First, first, curve.FirstLiftDeviationBound + 2e-9);
            await CheckPoint(point, new(secondUv.X, secondUv.Y), pair.Second, second, curve.SecondLiftDeviationBound + 2e-9);
        }
    }

    private static async Task CheckPoint(Point3d point, Point2d uv, LinearExtrusionSplineForm form,
        LinearExtrusionSurface3d extrusion, double tolerance)
    {
        await Assert.That(form.SplineDomain.Contains(uv, 1e-10)).IsTrue();
        var original = form.ToAnalyticParameters(form.SplineDomain.Clamp(uv));
        await Assert.That(form.AnalyticDomain.Contains(original)).IsTrue();
        await Assert.That(point.OffsetFrom(extrusion.Evaluate(original.X, original.Y)).Length).IsLessThanOrEqualTo(tolerance);
    }

    private static (LinearExtrusionSurface3d First, Bounds2d FirstDomain, LinearExtrusionSurface3d Second, Bounds2d SecondDomain)
        Fixture(int scenario)
    {
        if (scenario == 6)
            return (new(new LineSegment3d(default, new(2, 0, 0)), new(0, 1, 0)), new(0, 0, 1, 2),
                new(new LineSegment3d(new(1, -1, -1), new(1, 3, -1)), new(0, 0, 1)), new(0, 0, 1, 2));

        (Vector3d Center, Vector3d Sweep, double Min, double Max, double FirstMax) parameters = scenario switch
        {
            0 => (new(2, 0, .5), new(0, 0, 1), .25, 2d, 3d),
            1 => (new(2, 0, 3), new(0, 0, -1), .5, 2d, 2d),
            2 => (new(2, 0, 1), new(0, 0, 1), 0d, 1d, 1d),
            3 => (new(2, 0, 4), new(0, 0, 1), 0d, 1d, 3d),
            4 => (new(4, 0, 0), new(0, 0, 1), 0d, 1d, 3d),
            _ => (new(5, 0, 0), new(0, 0, 1), 0d, 1d, 3d),
        };
        var (center, sweep, min, max, firstMax) = parameters;
        return (new(new Circle3d(Frame3d.Identity, 2), new(0, 0, scenario == 1 ? 2 : 1)), new(0, 0, Math.Tau, firstMax),
            new(new Circle3d(Frame3d.Identity.Translate(center), 2), sweep), new(0, min, Math.Tau, max));
    }
}
