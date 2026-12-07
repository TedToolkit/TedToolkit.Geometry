namespace TedToolkit.Geometry.Tests.BSplineSurfaceTests;

internal sealed class PolynomialTrimBoundsTests
{
    private static ReadOnlySpan<double> LinearKnots => [0, 0, 1, 1];
    private static ReadOnlySpan<double> QuadraticKnots => [0, 0, 0, 1, 1, 1];

    [Test]
    public async Task Should_enclose_first_partials_on_a_single_isocurve_and_continued_strips()
    {
        var native = (await ReadNative())["strip-bounds"];
        var surface = Quadratic();
        (SurfaceParameterAxis Axis, ParameterInterval Across, double Beyond, double BeyondAcross)[] cases =
        [
            (SurfaceParameterAxis.U, new(.2), 0, 0), (SurfaceParameterAxis.U, new(.2, .8), 0, 0),
            (SurfaceParameterAxis.V, new(.95, 1), .04, .1), (SurfaceParameterAxis.U, new(0, 1 + 1e-12), .05, .02),
        ];
        for (var i = 0; i < cases.Length; i++)
        {
            var (axis, across, beyond, beyondAcross) = cases[i];
            await Assert.That(surface.TryGetPolynomialPartialBound(axis, across, out var bound, beyond, beyondAcross)).IsTrue();
            await Assert.That(bound).IsEqualTo(native[i]).Within(1e-12);
            var extremeAcross = Math.Min(1, across.Max) + beyondAcross;
            var sampled = axis == SurfaceParameterAxis.U
                ? surface.EvaluateWithDerivatives(1 + beyond, extremeAcross).DerivativeU
                : surface.EvaluateWithDerivatives(extremeAcross, 1 + beyond).DerivativeV;
            var exact = double.Hypot(2 * (1 + beyond), extremeAcross);
            await Assert.That(sampled.Length).IsEqualTo(exact).Within(1e-12);
            await Assert.That(bound).IsGreaterThanOrEqualTo(exact);
        }
    }

    [Test]
    public async Task Should_put_a_corner_trim_on_both_ranges_without_losing_its_authored_parameters()
    {
        var native = (await ReadNative())["corner-repair"];
        var surface = Flat();
        var corner = new BSplineCurve2d(1, [new(-1e-6, -1e-6), new(.5, .5)], LinearKnots);
        await Assert.That(surface.TryConstrainParameterCurve(corner, 1e-3, out var accepted, out var bound)).IsTrue();
        var repaired = (BSplineCurve2d)accepted!;
        await Assert.That(bound).IsEqualTo(native[0]).Within(1e-18);
        await Assert.That(repaired.ControlPoints.ToArray()).IsEquivalentTo(new Point2d[] { default, new(.5, .5) });
        await Assert.That(repaired.Knots.SequenceEqual(corner.Knots)).IsTrue();
        await Assert.That(surface.TryConstrainParameterCurve(corner, 1e-6, out _, out _)).IsEqualTo(native[1] == 0);
        await Assert.That(surface.TryConstrainParameterCurve(repaired, 0, out var unchanged, out var noMove)).IsTrue();
        await Assert.That(ReferenceEquals(unchanged, repaired)).IsEqualTo(native[2] == 1);
        await Assert.That(noMove).IsEqualTo(0);

        SurfaceParameterEdgeUse[] loop =
        [
            Edge(default, new(.5, .5), repaired), Edge(new(.5, .5), new(.1, .7)), Edge(new(.1, .7), default),
        ];
        await Assert.That(SurfaceParameterCurves.TryRecoverLoop(surface.Spline, loop, out var recovered)).IsTrue();
        await Assert.That(recovered![0].Evaluate(0)).IsEqualTo(default(Point2d));

        static SurfaceParameterEdgeUse Edge(Point2d a, Point2d b, BSplineCurve2d? curve = null) =>
            new(new(new LineSegment3d(new(a.X, a.Y, 0), new(b.X, b.Y, 0)), new(0, 1)),
                curve ?? new BSplineCurve2d(1, [a, b], LinearKnots));
    }

    [Test]
    public async Task Should_keep_positive_rational_pcurve_weights_and_bound_the_displacement_on_a_curved_patch()
    {
        var native = (await ReadNative())["rational-pcurve"];
        var surface = Quadratic();
        var curve = new HomogeneousBSplineCurve2d(2, [new(new(-.5e-4, -1e-4), .5), new(new(.36, .24), 1.2),
            new(new(1.2, 1.6), 2)], QuadraticKnots);
        await Assert.That(surface.TryConstrainParameterCurve(curve, 1e-2, out var trimmed, out var bound)).IsTrue();
        var repaired = (HomogeneousBSplineCurve2d)trimmed!;
        await Assert.That(bound).IsEqualTo(native[0]).Within(1e-16);
        await Assert.That(repaired.Knots.SequenceEqual(curve.Knots)).IsTrue();
        for (var i = 0; i < repaired.ControlPoints.Length; i++)
            await Assert.That(repaired.ControlPoints[i]).IsEqualTo(new HomogeneousPoint2d(
                new(native[1 + i * 3], native[2 + i * 3]), native[3 + i * 3]));

        var maximum = 0d;
        for (var i = 0; i <= 128; i++)
        {
            var p = curve.Evaluate(i / 128d);
            var q = repaired.Evaluate(i / 128d);
            maximum = Math.Max(maximum, surface.Evaluate(p.X, p.Y).OffsetFrom(surface.Evaluate(q.X, q.Y)).Length);
        }
        await Assert.That(maximum).IsGreaterThan(0);
        await Assert.That(maximum).IsLessThanOrEqualTo(bound);
    }

    [Test]
    public async Task Should_refuse_unrepresentable_and_nonpolynomial_supports()
    {
        var native = (await ReadNative())["refusals"];
        var overflow = new PeriodicSplineSurface3d(new HomogeneousBSplineSurface(1, 1,
            [new(new(1, 1, 1), 1e-310), new(new(1, 2, 1), 1e-310), new(new(2, 1, 1), 1e-310), new(new(2, 2, 1), 1e-310)],
            LinearKnots, LinearKnots));
        var varying = new PeriodicSplineSurface3d(new BSplineSurface(1, 1, FlatPoints(), LinearKnots, LinearKnots, [1, 1, 1, 2]));
        await Assert.That(overflow.TryGetPolynomialPartialBound(SurfaceParameterAxis.U, new(0, 1), out _)).IsEqualTo(native[0] == 0);
        await Assert.That(overflow.TryGetPolynomialPartialBound(SurfaceParameterAxis.U, new(0), out _)).IsEqualTo(native[1] == 0);
        await Assert.That(varying.TryGetPolynomialPartialBound(SurfaceParameterAxis.U, new(0, 1), out _)).IsEqualTo(native[2] == 0);
        await Assert.That(Flat().TryGetPolynomialPartialBound(SurfaceParameterAxis.U, new(1.1, 1.2), out _)).IsEqualTo(native[3] == 0);
        var repair = new BSplineCurve2d(1, [new(-1e-3, -1e-3), new(.75, .4)], LinearKnots);
        await Assert.That(varying.TryConstrainParameterCurve(repair, 1, out var curve, out _)).IsFalse();
        await Assert.That(curve is null).IsTrue();
    }

    private static Point3d[] FlatPoints() => [default, new(0, 1, 0), new(1, 0, 0), new(1, 1, 0)];

    [Test]
    public async Task Should_refuse_a_movement_bound_across_a_degree_zero_jump()
    {
        var net = new HomogeneousPoint3d[]
        {
            new(new(0, 0, 0), 1), new(new(0, 1, 0), 1),
            new(new(10, 0, 0), 1), new(new(10, 1, 0), 1),
        };
        var surface = new PeriodicSplineSurface3d(new HomogeneousBSplineSurface(0, 1, net, [0, .5, 1], LinearKnots));
        await Assert.That(surface.TryGetPolynomialPartialBound(SurfaceParameterAxis.U, new(.4), out _)).IsFalse();
        var trim = new BSplineCurve2d(1, [new(-.5, .4), new(1, .4)], LinearKnots);
        await Assert.That(surface.TryConstrainParameterCurve(trim, 0, out var rejected, out _)).IsFalse();
        await Assert.That(rejected is null).IsTrue();
    }

    private static PeriodicSplineSurface3d Flat() =>
        new PeriodicSplineSurface3d(new BSplineSurface(1, 1, FlatPoints(), LinearKnots, LinearKnots)).WithBoundaryContinuation();

    private static PeriodicSplineSurface3d Quadratic()
    {
        var points = new Point3d[9];
        for (var i = 0; i < 3; i++)
            for (var j = 0; j < 3; j++)
                points[3 * i + j] = new(i == 2 ? 1 : 0, j == 2 ? 1 : 0, i * j / 4d);
        return new PeriodicSplineSurface3d(new BSplineSurface(2, 2, points, QuadraticKnots, QuadraticKnots)).WithBoundaryContinuation();
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("polynomial_trim_bounds", "TEDTOOLKIT_POLYNOMIAL_TRIM_SOLIDCORE_REFERENCE");
}
