namespace TedToolkit.Geometry.Tests;

internal sealed class SplineTraceFittingTests
{
    [Test]
    [Arguments("parabolic", false)]
    [Arguments("rational", true)]
    public async Task Should_fit_spatial_and_uv_curves_with_common_parameters(string name, bool rational)
    {
        var native = (await SolidCoreReference.ReadObservations("spline_trace_fit", "TEDTOOLKIT_SPLINE_TRACE_FIT_SOLIDCORE_REFERENCE"))[name];
        var (surface, plane) = Surfaces(rational);
        const double tolerance = 1e-6;
        var trace = new[] { 0d, .28, .62, 1 }.Select(u =>
        {
            var point = surface.Evaluate(u, .2);
            return new SurfaceIntersectionSample(point, new(u, .2), new(point.X, point.Y));
        }).ToArray();
        await Assert.That(SurfaceIntersections.TryFitSplineTrace(surface, plane, trace, tolerance, out var result)).IsTrue();
        var fit = result!;
        await Assert.That(fit.IsTangent).IsEqualTo(native[0] == 3);
        await Assert.That(fit.MaximumSampledDeviation).IsLessThanOrEqualTo(tolerance);
        await Assert.That(native[1]).IsLessThanOrEqualTo(tolerance);
        await Assert.That(fit.Curve.DomainEnd).IsEqualTo(native[2]).Within(.002);
        await Assert.That(fit.FirstParameters.Knots.SequenceEqual(fit.Curve.Knots)).IsTrue();
        await Assert.That(fit.SecondParameters.Knots.SequenceEqual(fit.Curve.Knots)).IsTrue();
        await Assert.That(fit.Curve.ControlPoints.Length).IsGreaterThan(2 * trace.Length);

        for (var i = 3; i < native.Length; i += 7)
        {
            var target = new Point3d(native[i], native[i + 1], native[i + 2]);
            var guess = fit.Curve.DomainEnd * Math.Clamp(native[i + 3], 0, 1);
            var hit = fit.Curve.DropPoint(target, new(InitialParameter: guess), new(0, fit.Curve.DomainEnd)).Solution;
            await Assert.That(hit.HasValue).IsTrue();
            var t = hit!.Value.Parameters.Min;
            await Assert.That(hit.Value.Distance).IsLessThanOrEqualTo(2 * tolerance);
            var uv = fit.FirstParameters.Evaluate(t);
            var st = fit.SecondParameters.Evaluate(t);
            await Assert.That(uv.X).IsEqualTo(native[i + 3]).Within(2 * tolerance);
            await Assert.That(uv.Y).IsEqualTo(native[i + 4]).Within(2 * tolerance);
            await Assert.That(st.X).IsEqualTo(native[i + 5]).Within(2 * tolerance);
            await Assert.That(st.Y).IsEqualTo(native[i + 6]).Within(2 * tolerance);
        }
    }

    [Test]
    [Arguments("parabolic", false)]
    [Arguments("rational", true)]
    public async Task Should_recover_chart_parameters_from_pinned_intersection_witnesses(string name, bool rational)
    {
        var native = (await SolidCoreReference.ReadObservations("spline_trace_fit", "TEDTOOLKIT_SPLINE_TRACE_FIT_SOLIDCORE_REFERENCE"))[name];
        var (surface, _) = Surfaces(rational);
        var patch = SurfaceIntersections.PrepareSplineIntersectionPatch(surface);
        Point2d? previous = null;
        for (var i = 3; i < native.Length; i += 7)
        {
            var uv = surface.ActiveSurfaceBounds.Clamp(new(native[i + 3], native[i + 4]));
            var point = surface.Evaluate(uv.X, uv.Y);
            await Assert.That(patch.TryPlacePoint(point, out var found, previous)).IsTrue();
            await Assert.That(found.X).IsEqualTo(uv.X).Within(1e-9);
            await Assert.That(found.Y).IsEqualTo(uv.Y).Within(1e-9);
            previous = found;
        }
    }

    [Test]
    public async Task Should_reseed_at_a_knot_and_across_a_periodic_seam()
    {
        var w = Math.Sqrt(.5);
        Point2d[] ring = [new(1, 0), new(1, 1), new(0, 1), new(-1, 1), new(-1, 0),
            new(-1, -1), new(0, -1), new(1, -1), new(1, 0)];
        var surface = new BSplineSurface(2, 1,
            ring.SelectMany(p => new[] { new Point3d(p.X, p.Y, 0), new(p.X, p.Y, 1) }).ToArray(),
            [0, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 4], [0, 0, 1, 1],
            Enumerable.Range(0, 18).Select(i => i / 2 % 2 == 0 ? 1d : w).ToArray());
        var patch = SurfaceIntersections.PrepareSplineIntersectionPatch(surface);
        var native = await ReadPlacements();
        foreach (var (key, seed, expected) in new[] { ("knot", .96, 1.14), ("seam", 3.96, .04) })
        {
            var point = surface.Evaluate(expected, .3);
            var observed = native[key];
            await Assert.That(patch.TryPlacePoint(point, out var uv, new(seed, .3))).IsEqualTo(observed[0] == 1);
            await Assert.That(uv.X).IsEqualTo(observed[1]).Within(1e-9);
            await Assert.That(uv.Y).IsEqualTo(observed[2]).Within(1e-9);
            await Assert.That(surface.ActiveSurfaceBounds.Contains(uv)).IsTrue();
        }
    }

    [Test]
    public async Task Should_distinguish_end_cell_continuation_from_an_off_surface_point()
    {
        var (_, plane) = Surfaces(false);
        var patch = SurfaceIntersections.PrepareSplineIntersectionPatch(plane);
        var native = await ReadPlacements();
        var extension = native["extension"];
        await Assert.That(patch.TryPlacePoint(new(-2.4, .3, .2), out var uv)).IsEqualTo(extension[0] == 1);
        await Assert.That(uv.X).IsEqualTo(extension[1]).Within(1e-12);
        await Assert.That(uv.Y).IsEqualTo(extension[2]).Within(1e-12);
        await Assert.That(patch.TryPlacePoint(new(-2.4, .3, .21), out _, uv)).IsEqualTo(native["off-surface"][0] == 1);
    }

    [Test]
    public async Task Should_keep_periodic_tangents_and_reject_inconsistent_input_lifts()
    {
        var (_, plane) = Surfaces(false);
        SurfaceIntersectionSample[] loop = [Witness(1, 0), Witness(0, 1), Witness(-1, 0), Witness(0, -1)];
        await Assert.That(SurfaceIntersections.TryFitSplineTrace(plane, plane, loop, 1e-8, out var result, isClosed: true)).IsTrue();
        var curve = result!.Curve;
        await Assert.That(result.IsTangent).IsTrue();
        var first = curve.EvaluateWithDerivative(curve.DomainStart);
        var last = curve.EvaluateWithDerivative(curve.DomainEnd, SplineKnotSide.Left);
        await Assert.That(first.Point).IsEqualTo(last.Point);
        await Assert.That(first.Derivative.Subtract(last.Derivative).Length).IsLessThanOrEqualTo(1e-12);
        loop[0] = new(new(1, 0, .21), new(1, 0), new(1, 0));
        await Assert.That(SurfaceIntersections.TryFitSplineTrace(plane, plane, loop, 1e-8, out _)).IsFalse();

        static SurfaceIntersectionSample Witness(double x, double y) => new(new(x, y, .2), new(x, y), new(x, y));
    }

    private static (BSplineSurface Curtain, BSplineSurface Plane) Surfaces(bool rational)
    {
        Point2d[] points = rational ? [new(1, 0), new(1, 1), new(0, 1)] : [new(0, 0), new(.5, 0), new(1, 1)];
        var w = Math.Sqrt(.5);
        var curtain = new BSplineSurface(2, 1, points.SelectMany(p => new[] { new Point3d(p.X, p.Y, 0), new(p.X, p.Y, 1) }).ToArray(),
            [0, 0, 0, 1, 1, 1], [0, 0, 1, 1], rational ? [1, 1, w, w, 1, 1] : []);
        var plane = new BSplineSurface(1, 1, [new(-2, -2, .2), new(-2, 2, .2), new(2, -2, .2), new(2, 2, .2)],
            [-2, -2, 2, 2], [-2, -2, 2, 2]);
        return (curtain, plane);
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadPlacements() =>
        SolidCoreReference.ReadObservations("spline_point_placement", "TEDTOOLKIT_SPLINE_POINT_PLACEMENT_SOLIDCORE_REFERENCE");
}
