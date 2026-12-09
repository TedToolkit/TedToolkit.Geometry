namespace TedToolkit.Geometry.Tests.BSplineSurfaceTests;

internal sealed class NearCollapsedIsocurvesTests
{
    private static ReadOnlySpan<double> LinearKnots => [0, 0, 1, 1];
    private static ReadOnlySpan<double> QuadraticKnots => [0, 0, 0, 1, 1, 1];

    [Test]
    public async Task Should_charge_twice_the_bounded_movement_before_answering_a_flat_patch()
    {
        var native = (await ReadNative())["near-bilinear"];
        var spline = Flat(new(0, 1), new(0, 1), 10, 10);
        var surface = new PeriodicSplineSurface3d(spline);
        (Point2d Point, double Reach)[] queries =
        [
            (new(1 + 1e-5, .5), 1e-3), (new(1 + 1e-5, .5), 2e-4), (new(1 + 1e-5, .5), 1e-4),
            (new(1 + 1e-5, .5), 0), (new(1 + 1e-12, .5), 0), (new(-1e-5, .5), 1e-3),
            (new(1 + 1e-6, 1 + 1e-6), 5e-5), (new(1 + 1e-6, 1 + 1e-6), 4e-5),
        ];
        await Compare(surface, native, queries);

        var point = queries[0].Point;
        var bounded = CertifiedSplinePartials.TryBoundKnotRangeShift(new(spline), point, out var uv, out var debit, out var moved);
        await Assert.That(bounded && moved).IsTrue();
        await Assert.That(uv).IsEqualTo(new Point2d(1, .5));
        var exact = 2 * (point.X - 1) * 10;
        await Assert.That(debit.ToDouble()).IsGreaterThanOrEqualTo(exact);
        await Assert.That(debit.ToDouble()).IsLessThan(exact * (1 + 1e-9));
        await Assert.That(surface.TryClassifyCollapsedIsocurvesNear(point.X, point.Y, out _, debit.ToDouble())).IsFalse();
    }

    [Test]
    public async Task Should_distinguish_a_boundary_pole_from_a_row_that_exceeds_the_remaining_reach()
    {
        var native = await ReadNative();
        var peak = new BSplineSurface(1, 1, [default, new(0, 10, 0), new(10, 5, 0), new(10, 5, 0)], LinearKnots, LinearKnots);
        var surface = new PeriodicSplineSurface3d(peak);
        var uv = new Point2d(1 + 1e-6, .3);
        await Compare(surface, native["near-pole"], [(uv, 1e-3), (uv, 2e-6), (uv, 0)]);
        var chart = SurfaceBoundaryExtent.ExtentChart.FromSurface(peak);
        await Assert.That(chart.PoleAt(uv, 1e-3)).IsEqualTo(SurfaceSingularDirections.V);
        Action tooFar = () => chart.PoleAt(uv, 2e-6);
        await Assert.That(tooFar).Throws<ArithmeticException>();

        var small = new PeriodicSplineSurface3d(Flat(new(0, 1), new(0, 1), 10, 2e-4));
        await Compare(small, native["near-spent-reach"],
            [(new(1, .5), 3e-4), (new(1 + 1e-5, .5), 3e-4), (new(1 + 1e-5, .5), 4.001e-4)]);
    }

    /// <summary>Preserves the archived endpoint rounding and common positive weight controls.</summary>
    [Test]
    public async Task Should_preserve_rounded_endpoints_and_common_positive_weights()
    {
        var native = (await ReadNative())["near-weights"];
        Point3d[] points = [default, new(0, 1, 0), new(1, 0, 0), new(1, 1, 0)];
        var changing = new PeriodicSplineSurface3d(new BSplineSurface(1, 1, points, LinearKnots, LinearKnots, [1, 1, 1, 2]));
        var uniform = new PeriodicSplineSurface3d(new HomogeneousBSplineSurface(1, 1,
            [.. points.Select(p => HomogeneousPoint3d.FromCartesian(p, 2))], LinearKnots, LinearKnots));
        // The old archive's first row predates the pinned one-axis rational bound.
        await Assert.That(native[0]).IsEqualTo(-1d);
        await Compare(changing, native[1..2], [(new(1 + 1e-12, .5), 0)]);
        await Compare(uniform, native[2..], [(new(1 + 1e-3, .5), 1)]);
    }

    /// <summary>Certifies the pinned rational single-axis departures and retains the double-axis and reach refusals.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_classify_one_axis_past_the_knots_of_a_rational_bilinear_patch(bool homogeneous)
    {
        Point3d[] points = [default, new(0, 1, 0), new(1, 0, 0), new(1, 1, 0)];
        double[] weights = [1, 1, 1, 2];
        var surface = homogeneous
            ? new PeriodicSplineSurface3d(new HomogeneousBSplineSurface(1, 1,
                [.. points.Select((point, i) => HomogeneousPoint3d.FromCartesian(point, weights[i]))], LinearKnots, LinearKnots))
            : new PeriodicSplineSurface3d(new BSplineSurface(1, 1, points, LinearKnots, LinearKnots, weights));

        // The pinned tests.rs bilinear patch answers one small overrun and refuses two or a far overrun.
        // At u=1.1 the largest continued control step is .1 and the weight cross term is .1.
        // With least weight 1, largest 2.1 and enclosing radius <.503, the debit is <.663.
        await Compare(surface, [0, 0, 0, -1, -1, -1],
        [
            (new(1 + 1e-3, .5), 1), (new(.5, 1 + 1e-7), 1e-4), (new(1.1, .5), 1),
            (new(1 + 1e-3, 1 + 1e-3), 1), (new(3, .5), 1), (new(1 + 1e-3, .5), 0),
        ]);
    }

    /// <summary>Charges a certified rational derivative strip across the whole cylinder with a strict reach boundary.</summary>
    [Test]
    public async Task Should_charge_the_whole_continued_quarter_cylinder_strip()
    {
        var w = Math.Sqrt(.5);
        var spline = new BSplineSurface(2, 1,
            [new(3, 0, 0), new(3, 0, 2), new(3, 3, 0), new(3, 3, 2), new(0, 3, 0), new(0, 3, 2)],
            QuadraticKnots, LinearKnots, [1, 1, w, w, 1, 1]);
        var surface = new PeriodicSplineSurface3d(spline);
        const double overrun = 1e-4;
        var point = new Point2d(1 + overrun, .5);
        var bounded = CertifiedSplinePartials.TryBoundKnotRangeShift(new(spline), point, out var uv, out var debit, out var moved);
        await Assert.That(bounded && moved).IsTrue();
        await Assert.That(uv).IsEqualTo(new Point2d(1, .5));
        var spent = debit.ToDouble();
        await Assert.That(spent).IsGreaterThanOrEqualTo(2 * overrun * 2 * w * 3);
        await Assert.That(spent).IsLessThan(2 * overrun * 20);
        await Compare(surface, [-1, -1, 0], [(point, .0001), (point, spent), (point, .005)]);
    }

    /// <summary>Answers a rational boundary pole within reach and refuses a continuation whose weight reaches zero.</summary>
    [Test]
    public async Task Should_keep_the_denominator_certificate_separate_from_the_pole_test()
    {
        var pole = new PeriodicSplineSurface3d(new BSplineSurface(1, 1,
            [default, new(0, 10, 0), new(10, 5, 0), new(10, 5, 0)], LinearKnots, LinearKnots, [1, 1, 1, 2]));
        await Compare(pole, [2, -1], [(new(1 + 1e-6, .3), 1e-3), (new(1 + 1e-6, .3), 2e-6)]);

        var singular = new PeriodicSplineSurface3d(new BSplineSurface(1, 1,
            [default, new(0, 1, 0), new(1, 0, 0), new(1, 1, 0)], LinearKnots, LinearKnots, [1, 1, .5, .5]));
        await Compare(singular, [-1], [(new(2, .5), 10)]);
    }

    [Test]
    public async Task Should_answer_the_step_parameter_overruns_and_wrap_closed_axes_without_spending_reach()
    {
        var native = await ReadNative();
        var moon = new PeriodicSplineSurface3d(Flat(new(.076579574233648, 14.393741175797247), new(2.314966172279155, 7.627145784997975),
            25.4, 25.4));
        const double r = .355599999999977;
        var tork = new PeriodicSplineSurface3d(Flat(new(-r, r), new(-r, r), 10, 10));
        await Compare(moon, native["near-step"][..1], [(new(2.080136380739515, 7.62716387189905), 2.54e-3)]);
        await Compare(tork, native["near-step"][1..], [(new(.35560009764949707, 2.8421709430403982e-14), 1e-3),
            (new(-.35560009764949985, -2.0605739337042883e-14), 1e-3)]);

        var closed = new PeriodicSplineSurface3d(new BSplineSurface(2, 1,
            [default, new(0, 1, 0), new(1, 0, 0), new(1, 1, 0), default, new(0, 1, 0)], QuadraticKnots, LinearKnots));
        await Assert.That(closed.IsPeriodicU).IsTrue();
        await Compare(closed, native["near-periodic"], [(new(2.25, .4), 0)]);
    }

    [Test]
    public async Task Should_enclose_the_continued_isocurves_when_both_axes_move()
    {
        // Bernstein net for (u^2, v^2, uv) on [0, 1]^2.
        var net = new Point3d[9];
        for (var i = 0; i < 3; i++)
            for (var j = 0; j < 3; j++)
                net[3 * i + j] = new(i == 2 ? 1 : 0, j == 2 ? 1 : 0, i * j / 4d);
        var spline = new BSplineSurface(2, 2, net, QuadraticKnots, QuadraticKnots);
        var surface = new PeriodicSplineSurface3d(spline).WithBoundaryContinuation();
        var point = new Point2d(1.02, 1.03);
        var bounded = CertifiedSplinePartials.TryBoundKnotRangeShift(new(spline), point, out var uv, out var debit, out var moved);
        await Assert.That(bounded && moved).IsTrue();
        await Assert.That(uv).IsEqualTo(new Point2d(1, 1));

        var max = surface.Evaluate(point.X, point.Y).OffsetFrom(surface.Evaluate(uv.X, uv.Y)).Length;
        for (var i = 0; i <= 128; i++)
        {
            var t = i / 128d;
            max = Math.Max(max, surface.Evaluate(point.X, t).OffsetFrom(surface.Evaluate(uv.X, t)).Length);
            max = Math.Max(max, surface.Evaluate(t, point.Y).OffsetFrom(surface.Evaluate(t, uv.Y)).Length);
        }
        await Assert.That(2 * max).IsLessThanOrEqualTo(debit.ToDouble());
    }

    private static BSplineSurface Flat(ParameterInterval u, ParameterInterval v, double uSpeed, double vSpeed) =>
        new(1, 1, [new(u.Min * uSpeed, v.Min * vSpeed, 0), new(u.Min * uSpeed, v.Max * vSpeed, 0),
            new(u.Max * uSpeed, v.Min * vSpeed, 0), new(u.Max * uSpeed, v.Max * vSpeed, 0)],
            [u.Min, u.Min, u.Max, u.Max], [v.Min, v.Min, v.Max, v.Max]);

    private static async Task Compare(PeriodicSplineSurface3d surface, double[] native, (Point2d Point, double Reach)[] queries)
    {
        await Assert.That(native.Length).IsEqualTo(queries.Length);
        for (var i = 0; i < queries.Length; i++)
        {
            var (point, reach) = queries[i];
            var classified = surface.TryClassifyCollapsedIsocurvesNear(point.X, point.Y, out var axes, reach);
            await Assert.That(classified ? (double)axes : -1).IsEqualTo(native[i]).Because($"UV {point}, reach {reach}");
            if (!classified)
                await Assert.That(axes).IsEqualTo(SurfaceSingularDirections.None);
        }
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("periodic_surfaces", "TEDTOOLKIT_PERIODIC_SURFACES_SOLIDCORE_REFERENCE");
}
