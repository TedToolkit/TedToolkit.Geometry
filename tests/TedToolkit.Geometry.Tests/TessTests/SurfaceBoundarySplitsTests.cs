using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class SurfaceBoundarySplitsTests
{
    private static readonly Bounds2d Square = new(0, 0, 1, 1);

    [Test]
    [Arguments("plane-u", SurfaceParameterAxis.U)]
    [Arguments("plane-v", SurfaceParameterAxis.V)]
    [Arguments("rational-u", SurfaceParameterAxis.U)]
    [Arguments("rational-v", SurfaceParameterAxis.V)]
    public async Task Should_extract_the_native_boundary_curves_in_the_varying_parameter(string key, SurfaceParameterAxis fixedAxis)
    {
        var reference = (await ReadReference())[key];
        var surface = key.StartsWith("rational", StringComparison.Ordinal) ? Quarter() : Plane();
        var curves = surface.CreateIsoBoundaries(fixedAxis, surface.ActiveSurfaceBounds);
        ICurve3d[] boundaries = [curves.Minimum, curves.Maximum];
        for (var i = 0; i < boundaries.Length; i++)
        {
            var curve = boundaries[i];
            await Assert.That(curve).IsTypeOf<BSplineCurve>();
            await Assert.That(curve.DomainStart).IsEqualTo(reference[20 * i]);
            await Assert.That(curve.DomainEnd).IsEqualTo(reference[20 * i + 16]);
            for (var j = 0; j < 5; j++)
            {
                var offset = 20 * i + 4 * j;
                var point = curve.Evaluate(reference[offset]);
                var expected = new Point3d(reference[offset + 1], reference[offset + 2], reference[offset + 3]);
                await Assert.That(point.OffsetFrom(expected).Length).IsLessThanOrEqualTo(1e-12);
            }
        }
    }

    [Test]
    public async Task Should_keep_analytic_positions_and_derivatives_in_a_clipped_chart()
    {
        var cylinder = new CylinderSurface3d(Frame3d.Identity, 2);
        var window = new Bounds2d(-.25, 2, .55, 5);
        var (lower, upper) = cylinder.CreateIsoBoundaries(SurfaceParameterAxis.V, window);
        await Assert.That(lower.DomainStart).IsEqualTo(window.Min.X);
        await Assert.That(upper.DomainEnd).IsEqualTo(window.Max.X);
        await Assert.That(lower.Evaluate(.13)).IsEqualTo(cylinder.Evaluate(.13, 2));
        var jet = upper.EvaluateJet(0, SplineKnotSide.Right);
        await Assert.That(jet.Position.OffsetFrom(new(2, 0, 5)).Length).IsLessThanOrEqualTo(1e-14);
        await Assert.That(jet.FirstDerivative.Subtract(new(0, 2, 0)).Length).IsLessThanOrEqualTo(1e-14);
        await Assert.That(jet.SecondDerivative.Subtract(new(-2, 0, 0)).Length).IsLessThanOrEqualTo(1e-14);
    }

    [Test]
    public async Task Should_keep_both_endpoints_on_linear_boundaries_and_seed_even_length_segments()
    {
        var reference = await ReadReference();
        var plane = Plane();
        var axis = SurfaceParameterAxis.U;
        var flat = SurfaceGridSubdivision.FindBoundarySplits(plane, axis, Square, .01, Math.PI / 18, checkDiagonals: false);
        await Assert.That(flat.Parameters.SequenceEqual(reference["flat"])).IsTrue();
        await Assert.That(flat.ReachedLimit).IsFalse();
        var length = SurfaceGridSubdivision.FindBoundarySplits(plane, axis, Square, 0, maximumSideLength: .26);
        await Assert.That(length.Parameters.Length).IsEqualTo(reference["length-plane"].Length);
        foreach (var (index, parameter) in length.Parameters.Index())
            await Assert.That(parameter).IsEqualTo(reference["length-plane"][index]).Within(1e-12);
        await Assert.That(reference["length-refused"][0]).IsEqualTo(1d);
        await Assert.That(() => SurfaceGridSubdivision.FindBoundarySplits(plane, axis, Square, .01, maximumSideLength: 1e-100))
            .Throws<ArithmeticException>();
    }

    [Test]
    [Arguments(SurfaceParameterAxis.U, "saddle-u")]
    [Arguments(SurfaceParameterAxis.V, "saddle-v")]
    public async Task Should_use_both_diagonals_when_the_chart_sides_are_straight(SurfaceParameterAxis axis, string key)
    {
        var reference = await ReadReference();
        var saddle = Saddle();
        var without = SurfaceGridSubdivision.FindBoundarySplits(saddle, axis, Square, .01, checkDiagonals: false);
        await Assert.That(without.Parameters.SequenceEqual(reference["saddle-off"])).IsTrue();
        var result = SurfaceGridSubdivision.FindBoundarySplits(saddle, axis, Square, .01);
        await CheckSplits(result, reference[key]);
        await CheckCurveChords(result, saddle, t => new(t, t), .01, 0);
        await CheckCurveChords(result, saddle, t => axis == SurfaceParameterAxis.U ? new(t, 1 - t) : new(1 - t, t), .01, 0);
    }

    [Test]
    public async Task Should_split_interior_isocurves_when_both_boundaries_are_flat_and_keep_length_anchors()
    {
        var reference = await ReadReference();
        var bulge = Quadratic((i, j, _, _) => i == 1 && j == 1 ? 4 : 0);
        const SurfaceParameterAxis axis = SurfaceParameterAxis.U;
        var curvature = SurfaceGridSubdivision.FindBoundarySplits(bulge, axis, Square, .025, checkDiagonals: false);
        await CheckSplits(curvature, reference["bulge-interior"]);
        await CheckCurveChords(curvature, bulge, t => new(t, .4), .025, 0);
        await CheckCurveChords(curvature, bulge, t => new(t, .6), .025, 0);

        var spacing = SurfaceGridSubdivision.FindBoundarySplits(bulge, axis, Square, 0, maximumSideLength: .4);
        var combined = SurfaceGridSubdivision.FindBoundarySplits(bulge, axis, Square, .025, maximumSideLength: .4);
        await CheckSplits(combined, reference["bulge-length"]);
        await Assert.That(spacing.Parameters.All(parameter => combined.Parameters.Contains(parameter))).IsTrue();
        await CheckCurveChords(combined, bulge, t => new(t, .4), .025, .4);
    }

    [Test]
    public async Task Should_bound_the_tangent_angle_on_a_rational_chart()
    {
        var reference = await ReadReference();
        var surface = Quarter();
        var result = SurfaceGridSubdivision.FindBoundarySplits(surface, SurfaceParameterAxis.U,
            surface.ActiveSurfaceBounds, 0, Math.PI / 8);
        await CheckSplits(result, reference["rational-angle"]);
        var circle = surface.CreateIsoCurveAtV(0);
        for (var i = 1; i < result.Parameters.Length; i++)
        {
            var a = circle.EvaluateWithDerivative(result.Parameters[i - 1]).Derivative;
            var b = circle.EvaluateWithDerivative(result.Parameters[i]).Derivative;
            await Assert.That(a.AngleTo(b)).IsLessThanOrEqualTo(Math.PI / 8 + 1e-12);
        }
    }

    [Test]
    public async Task Should_report_a_line_limit_and_feed_boundary_splits_into_trimmed_meshing()
    {
        var saddle = Saddle();
        var capped = SurfaceGridSubdivision.FindBoundarySplits(saddle, SurfaceParameterAxis.U, Square, .0001, maximumLines: 2);
        await Assert.That(capped.ReachedLimit).IsTrue();
        await Assert.That(capped.Parameters.SequenceEqual(new[] { 0d, 1d })).IsTrue();

        Point2d[] corners = [new(0, 0), new(1, 0), new(1, 1), new(0, 1)];
        NurbsTrimVertex[] boundary = Array.ConvertAll(corners, uv => new NurbsTrimVertex(uv, saddle.Evaluate(uv.X, uv.Y)));
        var mesh = NurbsSurfaceTessellator.TessellateByBoundarySampling(saddle, [boundary], .01);
        await Assert.That(mesh.GridSize.U).IsGreaterThan(2);
        await Assert.That(mesh.GridSize.V).IsGreaterThan(2);
        await Assert.That(mesh.Triangles.IsEmpty).IsFalse();
        await Assert.That(boundary.All(vertex => mesh.Vertices.Any(candidate => candidate.Position == vertex.Position))).IsTrue();
        await Assert.That(mesh.RefinementLimitReached).IsFalse();
    }

    private static async Task CheckSplits(SurfaceGridLines actual, double[] native)
    {
        await Assert.That(actual.ReachedLimit).IsFalse();
        await Assert.That(actual.Parameters.Length).IsGreaterThan(2);
        await Assert.That(actual.Parameters[0]).IsEqualTo(native[0]);
        await Assert.That(actual.Parameters[^1]).IsEqualTo(native[^1]);
        var maxNativeInterval = Enumerable.Range(1, native.Length - 1).Max(i => native[i] - native[i - 1]);
        for (var i = 1; i < actual.Parameters.Length; i++)
        {
            var width = actual.Parameters[i] - actual.Parameters[i - 1];
            await Assert.That(width).IsGreaterThan(0);
            await Assert.That(width).IsLessThanOrEqualTo(maxNativeInterval * 1.5);
        }
    }

    private static async Task CheckCurveChords(SurfaceGridLines result, ISurface3d surface, Func<double, Point2d> at, double sag, double length)
    {
        Point3d Evaluate(double t)
        {
            var uv = at(t);
            return surface.Evaluate(uv.X, uv.Y);
        }

        for (var i = 1; i < result.Parameters.Length; i++)
        {
            var a = result.Parameters[i - 1];
            var b = result.Parameters[i];
            var origin = Evaluate(a);
            var chord = Evaluate(b).OffsetFrom(origin);
            if (length > 0)
                await Assert.That(chord.Length).IsLessThanOrEqualTo(length + 1e-8);
            await Assert.That(chord.TryNormalizeDirection(out var unit)).IsTrue();
            for (var k = 1; k < 4; k++)
                await Assert.That(Evaluate(double.Lerp(a, b, .25 * k)).OffsetFrom(origin).Cross(unit).Length).IsLessThanOrEqualTo(sag);
        }
    }

    private static BSplineSurface Plane() => Quadratic((_, _, _, _) => 0);
    private static BSplineSurface Saddle() => Quadratic((_, _, u, v) => 3 * u * v);

    private static BSplineSurface Quadratic(Func<int, int, double, double, double> height)
    {
        var points = new Point3d[9];
        for (var i = 0; i < 3; i++)
            for (var j = 0; j < 3; j++)
                points[i * 3 + j] = new(.5 * i, .5 * j, height(i, j, .5 * i, .5 * j));
        return new(2, 2, points, [0, 0, 0, 1, 1, 1], [0, 0, 0, 1, 1, 1]);
    }

    private static BSplineSurface Quarter() => new(2, 1,
        [new(5, 0, 0), new(5, 0, 10), new(5, 5, 0), new(5, 5, 10), new(0, 5, 0), new(0, 5, 10)],
        [0, 0, 0, 1, 1, 1], [0, 0, 10, 10], [1, 1, Math.Sqrt(.5), Math.Sqrt(.5), 1, 1]);

    private static Task<IReadOnlyDictionary<string, double[]>> ReadReference() =>
        SolidCoreReference.ReadObservations("surface_boundary_splits", "TEDTOOLKIT_SURFACE_BOUNDARY_SPLITS_REFERENCE");
}
