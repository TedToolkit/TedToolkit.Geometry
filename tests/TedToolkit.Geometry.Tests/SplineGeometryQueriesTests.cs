namespace TedToolkit.Geometry.Tests;

internal sealed class SplineGeometryQueriesTests
{
    [Test]
    public async Task Should_match_seeded_interior_boundary_and_wrapped_projections()
    {
        var native = await LoftCircleMatchingTests.ReadNative();
        var quarter = Quarter();
        var interior = quarter.SearchClosestPointFrom(new(2, 2, 0), .2, 1e-10, 1e-10);
        await Assert.That(interior.Status).IsEqualTo(SplineClosestPointStatus.Converged);
        await CheckSolution(interior.Best!.Value, native["spline-geometry-closest"], 0);
        await Assert.That(interior.Best.Value.Parameters.Min).IsEqualTo(.5).Within(1e-9);

        var boundary = Cubic().SearchClosestPointFrom(new(-5, 0, 0), .5, 1e-12, 1e-12);
        await CheckSearch(boundary, native["spline-geometry-boundary"]);
        await Assert.That(boundary.Best!.Value.Parameters.Min).IsEqualTo(0);

        var circle = new BSplineCurve(2,
            [new(1, 0, 0), new(1, 1, 0), new(0, 1, 0), new(-1, 1, 0), new(-1, 0, 0), new(-1, -1, 0), new(0, -1, 0), new(1, -1, 0), new(1, 0, 0)],
            [0, 0, 0, .25, .25, .5, .5, .75, .75, 1, 1, 1], [1, Weight, 1, Weight, 1, Weight, 1, Weight, 1]);
        var wrapped = circle.SearchClosestPointFrom(new(2, -.3, 0), .01, 1e-12, 1e-12);
        await CheckSearch(wrapped, native["spline-geometry-wrapped"]);
        await Assert.That(wrapped.Status).IsEqualTo(SplineClosestPointStatus.Converged);
        await Assert.That(wrapped.Best!.Value.Parameters.Min).IsGreaterThan(.9);
    }

    [Test]
    public async Task Should_iterate_from_an_interior_knot_using_the_higher_parameter_span()
    {
        var native = (await LoftCircleMatchingTests.ReadNative())["spline-geometry-knot-seed"];
        var corner = new BSplineCurve(1, [default, new(1, 0, 0), new(1, 1, 0)], [0, 0, .5, 1, 1]);
        var result = corner.SearchClosestPointFrom(new(.5, .75, 0), .5, 1e-12, 1e-12);
        await CheckSearch(result, native);
        await Assert.That(result.Status).IsEqualTo(SplineClosestPointStatus.Converged);
        await Assert.That(result.Best!.Value.Parameters.Min).IsEqualTo(.875).Within(1e-12);
    }

    [Test]
    public async Task Should_keep_the_best_visited_point_when_a_seeded_search_stops()
    {
        var native = await LoftCircleMatchingTests.ReadNative();
        var cubic = Cubic();
        var limited = cubic.SearchClosestPointFrom(new(2, 5, 0), .5, 1e-12, 1e-12, 1);
        await Assert.That(limited.Status).IsEqualTo(SplineClosestPointStatus.IterationLimit);
        await CheckSearch(limited, native["spline-geometry-limited"]);
        var empty = cubic.SearchClosestPointFrom(new(2, 5, 0), .5, 1e-12, 1e-12, 0);
        await Assert.That(empty.Status).IsEqualTo(SplineClosestPointStatus.IterationLimit);
        await CheckSearch(empty, native["spline-geometry-empty"]);
        await Assert.That(() => cubic.SearchClosestPointFrom(default, 2, 1e-9, 1e-9)).Throws<ArgumentOutOfRangeException>();

        var stationary = new BSplineCurve(2, [new(1, 0, 0), default, new(1, 0, 0)], [0, 0, 0, 1, 1, 1]);
        var stalled = stationary.SearchClosestPointFrom(new(0, 1, 0), .5, 1e-12, 1e-12);
        await Assert.That(stalled.Status).IsEqualTo(SplineClosestPointStatus.NumericalFailure);
        await Assert.That(stalled.Best!.Value.Point).IsEqualTo(new Point3d(.5, 0, 0));
    }

    [Test]
    public async Task Should_match_lengths_of_a_line_a_rational_arc_and_a_clipped_freeform_curve()
    {
        var native = (await LoftCircleMatchingTests.ReadNative())["spline-geometry-lengths"];
        var quarter = Quarter();
        var cubic = Cubic();
        var line = new BSplineCurve(1, [default, new(3, 4, 0)], [0, 0, 1, 1]);
        var full = new ParameterInterval(0, 1);
        var arcLength = quarter.GetArcLength(full, 1e-9, SplineCurveToleranceKind.Absolute);
        await Assert.That(arcLength).IsEqualTo(Math.PI / 2).Within(1e-10);
        await Assert.That(arcLength).IsEqualTo(native[0]).Within(1e-9);
        await Assert.That(quarter.GetArcLength(new(.3), 1e-9, SplineCurveToleranceKind.Absolute)).IsEqualTo(native[1]);
        await Assert.That(line.GetArcLength(full, 1e-6, SplineCurveToleranceKind.Relative)).IsEqualTo(native[2]);
        await Assert.That(cubic.GetArcLength(new(.21, .73), 1e-8, SplineCurveToleranceKind.Absolute)).IsEqualTo(native[3]).Within(2e-8);
        await Assert.That(cubic.GetArcLength(full, 1e-8, SplineCurveToleranceKind.Relative)).IsEqualTo(native[4]).Within(5e-8);
        await Assert.That(() => cubic.GetArcLength(new(-.1, .2), 1e-8, SplineCurveToleranceKind.Absolute)).Throws<ArgumentOutOfRangeException>();
    }

    [Test]
    public async Task Should_preserve_knot_parameters_and_match_pinned_polyline_samples()
    {
        var native = await LoftCircleMatchingTests.ReadNative();
        var corner = new BSplineCurve(1, [default, new(1, 0, 0), new(1, 1, 0)], [0, 0, .5, 1, 1]);
        await CheckVertices(corner.ApproximatePolyline(.1), native["spline-geometry-polyline-line"]);
        var quarter = Quarter();
        var arc = quarter.ApproximatePolyline(.007);
        await CheckVertices(arc, native["spline-geometry-polyline-arc"]);
        await CheckSag(quarter, arc, .007);

        var cubic = Cubic();
        var absolute = cubic.ApproximatePolyline(.001);
        var relative = cubic.ApproximatePolyline(.0001, SplineCurveToleranceKind.Relative);
        await Assert.That(relative.Length).IsGreaterThanOrEqualTo(absolute.Length);
        foreach (var (vertices, key) in new[] { (absolute, "cubic"), (relative, "relative") })
        {
            await Assert.That(vertices.Length).IsGreaterThan(4);
            await Assert.That(vertices[0].Parameter).IsEqualTo(0);
            await Assert.That(vertices[^1].Parameter).IsEqualTo(1);
            await Assert.That(vertices.Any(v => v.Parameter == .5)).IsTrue();
            await CheckVertices(vertices, native[$"spline-geometry-polyline-{key}"]);
        }
        await CheckSag(cubic, absolute, .001);
        await CheckSag(cubic, relative, .0001 * cubic.GetArcLength());
    }

    [Test]
    public async Task Should_certify_finite_chords_and_keep_two_limits_at_a_positional_jump()
    {
        var overshoot = new BSplineCurve(2, [default, new(5, 0, 0), new(1, 0, 0)], [0, 0, 0, 1, 1, 1]);
        var approximated = overshoot.ApproximatePolyline(.01);
        await Assert.That(approximated.Length).IsGreaterThan(2);
        await CheckSag(overshoot, approximated, .01);

        var jump = BSplineCurve.FromControlNet(1, [default, new(1, 0, 0), new(5, 0, 0), new(6, 0, 0)], [0, 0, .5, .5, 1, 1]);
        var vertices = jump.ApproximatePolyline(.01);
        await Assert.That(vertices.Length).IsEqualTo(4);
        await Assert.That(vertices[1]).IsEqualTo(new SplinePolylineVertex(.5, new(1, 0, 0), false));
        await Assert.That(vertices[2]).IsEqualTo(new SplinePolylineVertex(.5, new(5, 0, 0), true));
        await Assert.That(jump.GetArcLength(new(0, 1), 1e-8, SplineCurveToleranceKind.Absolute)).IsEqualTo(2);

        var constant = new BSplineCurve(2, [new(2, 3, 4), new(2, 3, 4), new(2, 3, 4)], [0, 0, 0, 1, 1, 1], [1, .5, 2]);
        await Assert.That(constant.ApproximatePolyline(.01, SplineCurveToleranceKind.Relative).Length).IsEqualTo(2);
        await Assert.That(() => overshoot.ApproximatePolyline(0)).Throws<ArgumentOutOfRangeException>();
    }

    private static double Weight => Math.Sqrt(.5);

    private static BSplineCurve Quarter() => new(2, [new(1, 0, 0), new(1, 1, 0), new(0, 1, 0)], [0, 0, 0, 1, 1, 1], [1, Weight, 1]);

    private static BSplineCurve Cubic() => new(3, [default, new(1, 2, 0), new(2, -1, 1), new(3, 1, 0), new(4, 0, 2)],
        [0, 0, 0, 0, .5, 1, 1, 1, 1]);

    private static async Task CheckSearch(SplineClosestPointSearch search, double[] native)
    {
        await Assert.That(search.Status == SplineClosestPointStatus.Converged).IsEqualTo(native[0] == 1);
        await Assert.That(search.Best.HasValue).IsEqualTo(native.Length == 5);
        if (search.Best is { } best)
            await CheckSolution(best, native, 1);
    }

    private static async Task CheckSolution(CurvePointSolution solution, double[] native, int offset)
    {
        await Assert.That(solution.Parameters.Min).IsEqualTo(native[offset]).Within(1e-9);
        var pinned = new Point3d(native[offset + 1], native[offset + 2], native[offset + 3]);
        await Assert.That(solution.Point.OffsetFrom(pinned).Length).IsLessThan(1e-9);
    }

    private static async Task CheckVertices(SplinePolylineVertex[] vertices, double[] native)
    {
        await Assert.That(vertices.Length * 4).IsEqualTo(native.Length);
        for (var i = 0; i < vertices.Length; i++)
        {
            var nativeIndex = 4 * i;
            var point = new Point3d(native[nativeIndex + 1], native[nativeIndex + 2], native[nativeIndex + 3]);
            await Assert.That(vertices[i].Parameter).IsEqualTo(native[nativeIndex]).Within(1e-13);
            await Assert.That(vertices[i].Point.OffsetFrom(point).Length).IsLessThan(1e-12);
        }
    }

    private static async Task CheckSag(BSplineCurve curve, SplinePolylineVertex[] vertices, double tolerance)
    {
        var maxSag = 0d;
        for (var i = 1; i < vertices.Length; i++)
        {
            var start = vertices[i - 1];
            var end = vertices[i];
            var chord = end.Point.OffsetFrom(start.Point);
            for (var j = 1; j < 16; j++)
            {
                var offset = curve.Evaluate(double.Lerp(start.Parameter, end.Parameter, j / 16d)).OffsetFrom(start.Point);
                var fraction = chord.LengthSquared == 0 ? 0 : Math.Clamp(offset.Dot(chord) / chord.LengthSquared, 0, 1);
                maxSag = Math.Max(maxSag, offset.Subtract(chord.Scale(fraction)).Length);
            }
        }
        await Assert.That(maxSag).IsLessThanOrEqualTo(tolerance);
    }
}
