namespace TedToolkit.Geometry.Tests;

internal sealed class SampledInterpolationTests
{
    private static readonly double[] Sites = [-.25, 0, .2, .7, 2];
    private static readonly Point3d[] CurveSamples = Sites.Select(t => new Point3d(t * t, t, t * (t - .5) * (t + 2))).ToArray();

    [Test]
    [Arguments("corner")]
    [Arguments("short")]
    [Arguments("no-tolerance")]
    [Arguments("closed")]
    [Arguments("indeterminate")]
    [Arguments("merge")]
    [Arguments("step")]
    [Arguments("original-span")]
    public async Task Should_preserve_polyline_samples_in_native_traversal_order(string name)
    {
        (Point3d[] Points, double Tolerance, double MinimumStep) data = name switch
        {
            "corner" => ([P(0, 0), P(1, 0), P(2, 0), P(2, 1)], .1, 0),
            "short" => ([P(0, 0), P(1, 0)], 5, 10),
            "no-tolerance" => ([P(0, 0), P(1, 0), P(2, 0), P(2, 1)], double.NaN, 0),
            "closed" => ([P(0, 0), P(1, 0), P(0, 1), P(0, 0)], 10, 2),
            "indeterminate" => ([P(0, 0), P(double.NaN, 0), P(2, 0)], 1, 0),
            "merge" => ([P(0, 0), P(1e-10, 0), P(1, 0)], 0, 1e-9),
            "step" => ([P(0, 0), P(10, 0), P(10, .09), P(20, .09)], .001, .1),
            _ => ([P(0, .7), P(1, -.4), P(2, -.4), P(3, -.2), P(4, .9)], .4, 1.05),
        };
        var (points, tolerance, minimumStep) = data;
        var native = await ReadNative();
        var expected = native[name].Select(index => points[(int)index]).ToArray();
        var actual = Polyline3d.SimplifyPoints(points, tolerance, minimumStep);
        await Assert.That(actual.AsSpan().SequenceEqual(expected)).IsTrue();
        if (name != "indeterminate")
            await Assert.That(new Polyline3d(points).Simplify(tolerance, minimumStep).Points.SequenceEqual(expected)).IsTrue();

        static Point3d P(double x, double y) => new(x, y, 0);
    }

    [Test]
    public async Task Should_simplify_a_closed_circle_within_model_space_tolerance()
    {
        const double tolerance = .05;
        var points = Enumerable.Range(0, 721).Select(i =>
        {
            var (sin, cos) = Math.SinCos(Math.Tau * (i % 720) / 720);
            return new Point3d(10 * cos, 10 * sin, 0);
        }).ToArray();
        var simplified = new Polyline3d(points).Simplify(tolerance).Points.ToArray();
        await Assert.That(simplified[0]).IsEqualTo(simplified[^1]);
        await Assert.That(simplified.Length).IsGreaterThanOrEqualTo(21).And.IsLessThanOrEqualTo(65);
        var worst = 0d;
        foreach (var point in points)
        {
            var nearest = double.PositiveInfinity;
            for (var i = 1; i < simplified.Length; i++)
                nearest = Math.Min(nearest, new LineSegment3d(simplified[i - 1], simplified[i]).ClosestPointTo(point).Distance);
            worst = Math.Max(worst, nearest);
        }
        await Assert.That(worst).IsLessThanOrEqualTo(tolerance);
        await Assert.That(Polyline3d.SimplifyPoints([], tolerance).Length).IsEqualTo(0);
        await Assert.That(Polyline3d.SimplifyPoints([points[0]], tolerance).AsSpan().SequenceEqual(points.AsSpan(0, 1))).IsTrue();
    }

    [Test]
    [Arguments(1)]
    [Arguments(2)]
    [Arguments(3)]
    [Arguments(4)]
    public async Task Should_interpolate_curve_samples_with_the_native_knots_and_controls(int degree)
    {
        var native = await ReadNative();
        var curve = BSplineCurve.Interpolate(CurveSamples, Sites, degree);
        await SplineSpaceTests.Match(curve.Knots.ToArray(), native[$"curve-{degree}-knots"], "averaged curve knots");
        await SplineSpaceTests.Match(curve.ControlPoints.ToArray().SelectMany(Xyz).ToArray(),
            native[$"curve-{degree}-controls"], "ordered curve controls");
        for (var i = 0; i < Sites.Length; i++)
            await Assert.That(curve.Evaluate(Sites[i]).OffsetFrom(CurveSamples[i]).Length).IsLessThan(1e-12);
    }

    [Test]
    public async Task Should_interpolate_the_native_cubic_tensor_and_preserve_axis_order()
    {
        var native = await ReadNative();
        var surface = BSplineSurface.InterpolateGrid(GridSamples(), Sites, Sites, 3, 3);
        await SplineSpaceTests.Match(surface.KnotsU.ToArray(), native["tensor-knots"], "U knots");
        await SplineSpaceTests.Match(surface.KnotsV.ToArray(), native["tensor-knots"], "V knots");
        var controls = surface.ControlPoints.ToArray();
        var nativeOrder = new List<double>(3 * controls.Length);
        for (var v = 0; v < Sites.Length; v++)
        for (var u = 0; u < Sites.Length; u++)
            nativeOrder.AddRange(Xyz(controls[u * Sites.Length + v]));
        await SplineSpaceTests.Match(nativeOrder.ToArray(), native["tensor-controls"], "tensor controls in native U-fast order");
        foreach (var u in Sites.Append(.31))
        foreach (var v in Sites.Append(.93))
            await Assert.That(surface.Evaluate(u, v).OffsetFrom(GridSample(u, v)).Length).IsLessThan(1e-12);
    }

    [Test]
    public async Task Should_refuse_the_same_invalid_interpolation_samples_as_native()
    {
        var native = await ReadNative();
        var nonfinite = CurveSamples.ToArray();
        nonfinite[0] = new(double.NaN, 0, 0);
        await Assert.That(() => BSplineCurve.Interpolate(CurveSamples, [0, 1, 1, 2, 3], 3)).Throws<ArgumentException>();
        await Assert.That(() => BSplineCurve.Interpolate(CurveSamples.AsSpan(0, 4), Sites, 3)).Throws<ArgumentException>();
        await Assert.That(() => BSplineCurve.Interpolate(nonfinite, Sites, 3)).Throws<ArgumentException>();
        await Assert.That(() => BSplineSurface.InterpolateGrid(GridSamples().AsSpan(0, 24), Sites, Sites, 3, 3)).Throws<ArgumentException>();
        await SplineSpaceTests.Match([1, 1, 1, 1], native["sample-refusals"], "native interpolation refusals");
    }

    private static Point3d GridSample(double u, double v) => new(u + 2 * v * v, u * u * u + v, u * v * v - u * u * v);

    private static Point3d[] GridSamples() => Sites.SelectMany(u => Sites.Select(v => GridSample(u, v))).ToArray();

    private static double[] Xyz(Point3d point) => [point.X, point.Y, point.Z];

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("sampled_interpolation", "TEDTOOLKIT_SAMPLED_INTERPOLATION_REFERENCE");
}
