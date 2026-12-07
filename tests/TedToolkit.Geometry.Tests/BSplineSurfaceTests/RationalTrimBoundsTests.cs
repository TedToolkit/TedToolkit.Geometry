namespace TedToolkit.Geometry.Tests.BSplineSurfaceTests;

internal sealed class RationalTrimBoundsTests
{
    private static ReadOnlySpan<double> LinearKnots => [0, 0, 1, 1];
    private static ReadOnlySpan<double> QuadraticKnots => [0, 0, 0, 1, 1, 1];

    [Test]
    [Arguments(0)]
    [Arguments(1)]
    public async Task Should_repair_the_pinned_step_corner_trims_with_a_continued_weight_bound(int index)
    {
        var native = await ReadNative();
        var data = native[$"corner-{index}-net"];
        var row = native[$"corner-{index}-repairs"];
        var past = row[0];
        var support = Corner(data);
        var surface = new PeriodicSplineSurface3d(support).WithBoundaryContinuation();
        var lateral = Line(new(data[0], -past), new(data[2], 0));
        var ruling = Line(new(data[0], 1), new(data[0], -past));
        var outsideBoth = Line(new(data[0] - 1e-6, -.001), new(data[2], .5));
        var actualLateral = await CompareRepair(surface, lateral, row[1], withinTwiceMovement: true);
        var actualRuling = await CompareRepair(surface, ruling, row[2]);
        await Assert.That(surface.TryConstrainParameterCurve(outsideBoth, .02, out _, out _)).IsEqualTo(row[3] >= 0);
        await Assert.That(actualLateral).IsGreaterThan(.008);
        await Assert.That(actualRuling).IsGreaterThan(.008);

        var coarse = CertifiedSplinePartials.TryBoundRationalPartial(new(support), alongU: false,
            new(-past, 1), new(data[0]), ScaledNumber.From(double.MaxValue), out var speed, out _);
        await Assert.That(coarse).IsTrue();
        await Assert.That(past * speed.ToDouble()).IsGreaterThan(.02);

        var translated = new PeriodicSplineSurface3d(Corner(data, index == 0 ? 1e6 : -1e6)).WithBoundaryContinuation();
        var moved = await CompareRepair(translated, lateral, native[$"corner-{index}-translated"][0], withinTwiceMovement: true);
        await Assert.That(moved).IsEqualTo(actualLateral).Within(1e-8);
    }

    [Test]
    public async Task Should_preserve_rational_trim_weights_when_repairing_on_a_variable_weight_support()
    {
        var native = await ReadNative();
        var data = native["corner-0-net"];
        var support = new PeriodicSplineSurface3d(Corner(data)).WithBoundaryContinuation();
        var past = native["corner-0-repairs"][0];
        var curve = new HomogeneousBSplineCurve2d(1,
            [new(new(data[0] * .25, -past * .25), .25), new(new(data[2] * 2, 0), 2)], LinearKnots);
        await Assert.That(support.TryConstrainParameterCurve(curve, .02, out var constrained, out var bound)).IsTrue();
        var repaired = (HomogeneousBSplineCurve2d)constrained!;
        await Assert.That(repaired.ControlPoints[0]).IsEqualTo(new HomogeneousPoint2d(new(data[0] * .25, 0), .25));
        await Assert.That(repaired.ControlPoints[1]).IsEqualTo(curve.ControlPoints[1]);
        await Assert.That(repaired.Knots.SequenceEqual(curve.Knots)).IsTrue();
        await Assert.That(MaximumMovement(support, curve, repaired)).IsLessThanOrEqualTo(bound);
        await Assert.That(support.TryConstrainParameterCurve(curve, 1e-4, out _, out _)).IsFalse();
    }

    [Test]
    public async Task Should_refuse_extreme_weight_products_a_vanishing_continuation_and_a_knot_jump()
    {
        var native = await ReadNative();
        double[] scales = [1, 1e-200, 1e-160, 1e200];
        var trim = Line(new(-.1, .5), new(.9, .5));
        for (var i = 0; i < scales.Length; i++)
        {
            var w = scales[i];
            var surface = new PeriodicSplineSurface3d(new HomogeneousBSplineSurface(1, 1,
                [new(default, w), new(new(0, w, 0), w), new(new(2 * w, 0, 2 * w), 2 * w),
                    new(new(2 * w, 2 * w, 4 * w), 2 * w)], LinearKnots, LinearKnots));
            var accepted = surface.TryConstrainParameterCurve(trim, 1, out _, out var bound);
            await Assert.That(accepted).IsEqualTo(native["extreme-weights"][i] >= 0);
            if (accepted)
                await Assert.That(bound).IsEqualTo(native["extreme-weights"][i]).Within(1e-10);
        }

        var weightRoot = new PeriodicSplineSurface3d(new BSplineSurface(1, 2,
            [default, new(0, .5, 0), new(0, 1, 0), new(1, 0, 0), new(1, .5, .5), new(1, 1, 1)],
            LinearKnots, QuadraticKnots, [1, 10, 1, 1, 10, 1]));
        await Assert.That(weightRoot.TryConstrainParameterCurve(Line(new(.3, -.1), new(.8, .5)), 10, out _, out _))
            .IsEqualTo(native["vanishing-continued-weight"][0] >= 0);

        var controls = new HomogeneousPoint3d[8];
        for (var i = 0; i < 4; i++)
            for (var j = 0; j < 2; j++)
                controls[i * 2 + j] = HomogeneousPoint3d.FromCartesian(new(i < 2 ? 0 : 100, j, 0), (i % 2) + 1);
        var jump = new PeriodicSplineSurface3d(new HomogeneousBSplineSurface(1, 1, controls, [0, 0, .5, .5, 1, 1], LinearKnots));
        await Assert.That(jump.TryConstrainParameterCurve(trim, 1, out _, out _)).IsFalse();
    }

    [Test]
    public async Task Should_bound_motion_caused_only_by_small_changes_in_weight()
    {
        var trim = Line(new(-.1, .5), new(.9, .5));
        foreach (var w in new[] { 1d, 2e-154 })
        {
            var net = new HomogeneousPoint3d[] { new(default, w), new(new(w * 1e-20, 0, 0), w),
                new(default, 2 * w), new(new(w * 1e-20, 0, 0), w) };
            var surface = new PeriodicSplineSurface3d(new HomogeneousBSplineSurface(1, 1, net, LinearKnots, LinearKnots))
                .WithBoundaryContinuation();
            await Assert.That(surface.TryConstrainParameterCurve(trim, 1e-18, out var repaired, out var bound)).IsTrue();
            var exact = 1e-20 * (1 / 1.9 - .5);
            await Assert.That(bound).IsGreaterThanOrEqualTo(exact);
            await Assert.That(MaximumMovement(surface, trim, repaired!)).IsEqualTo(exact).Within(1e-34);
        }
    }

    [Test]
    public async Task Should_enclose_partials_over_multiple_spans_and_the_continued_ends()
    {
        Point2d[] points = [default, new(1, 2), new(3, 2.5), new(4, 0)];
        double[] weights = [1, .2, 3, 1];
        var controls = new Point3d[8];
        var netWeights = new double[8];
        for (var i = 0; i < 4; i++)
            for (var j = 0; j < 2; j++)
            {
                controls[2 * i + j] = new(points[i].X, points[i].Y + .3 * j, 2 * j + .5 * points[i].X);
                netWeights[2 * i + j] = weights[i] * (1 + .5 * j);
            }
        var spline = new BSplineSurface(2, 1, controls, [0, 0, 0, .5, 1, 1, 1], LinearKnots, netWeights);
        foreach (var (support, alongU) in new[] { (spline, true), (spline.SwapUV(), false) })
        {
            var surface = new PeriodicSplineSurface3d(support).WithBoundaryContinuation();
            var sampled = 0d;
            for (var i = 0; i <= 108; i++)
                for (var j = 0; j <= 8; j++)
                {
                    var t = -.04 + 1.08 * i / 108;
                    var across = .1 + .1 * j;
                    var (_, du, dv) = alongU ? surface.EvaluateWithDerivatives(t, across) : surface.EvaluateWithDerivatives(across, t);
                    sampled = Math.Max(sampled, (alongU ? du : dv).Length);
                }
            var coarse = CertifiedSplinePartials.TryBoundRationalPartial(new(support), alongU, new(-.04, 1.04),
                new(.1, .9), ScaledNumber.From(double.MaxValue), out var first, out _);
            var refined = CertifiedSplinePartials.TryBoundRationalPartial(new(support), alongU, new(-.04, 1.04),
                new(.1, .9), default, out var final, out var error);
            await Assert.That(coarse && refined).IsTrue();
            await Assert.That(final.ToDouble()).IsGreaterThanOrEqualTo(sampled);
            await Assert.That(final.ToDouble()).IsLessThanOrEqualTo(first.ToDouble());
            await Assert.That(error.ToDouble()).IsLessThan(1e-12);
        }
    }

    [Test]
    public async Task Should_keep_a_nonzero_displacement_when_span_times_weight_exceeds_double_range()
    {
        const double length = 1e300;
        const double weight = 1e10;
        Point3d[] controls = [default, new(0, 1, 0), new(1, 0, 1), new(1, 1, 2)];
        var surface = new PeriodicSplineSurface3d(new BSplineSurface(1, 1, controls, [0, 0, length, length], LinearKnots,
            [weight, weight, 2 * weight, 2 * weight])).WithBoundaryContinuation();
        var trim = Line(new(-.1 * length, .5), new(.9 * length, .5));
        await Assert.That(surface.TryConstrainParameterCurve(trim, 1, out var repaired, out var bound)).IsTrue();
        var movement = MaximumMovement(surface, trim, repaired!);
        await Assert.That(movement).IsGreaterThan(.1);
        await Assert.That(bound).IsGreaterThanOrEqualTo(movement);
    }

    private static HomogeneousBSplineSurface Corner(double[] data, double translation = 0)
    {
        var net = new HomogeneousPoint3d[15];
        for (var i = 0; i < 5; i++)
            for (var j = 0; j < 3; j++)
            {
                var k = 3 + 4 * (j * 5 + i);
                var w = data[k + 3];
                net[i * 3 + j] = new(new(data[k] + translation * w, data[k + 1] - translation * w, data[k + 2]), w);
            }
        var (a, b, c) = (data[0], data[1], data[2]);
        return new(3, 2, net, [a, a, a, a, b, c, c, c, c], QuadraticKnots);
    }

    private static async Task<double> CompareRepair(PeriodicSplineSurface3d surface, BSplineCurve2d curve, double native,
        bool withinTwiceMovement = false)
    {
        await Assert.That(surface.TryConstrainParameterCurve(curve, .02, out var repaired, out var bound)).IsTrue();
        await Assert.That(bound).IsEqualTo(native).Within(2e-8);
        var movement = MaximumMovement(surface, curve, repaired!);
        await Assert.That(movement).IsLessThanOrEqualTo(bound);
        if (withinTwiceMovement)
            await Assert.That(bound).IsLessThanOrEqualTo(2 * movement);
        return movement;
    }

    private static double MaximumMovement(PeriodicSplineSurface3d surface, ICurve2d original, ICurve2d repaired)
    {
        var movement = 0d;
        for (var i = 0; i <= 256; i++)
        {
            var p = original.Evaluate(i / 256d);
            var q = repaired.Evaluate(i / 256d);
            movement = Math.Max(movement, surface.Evaluate(p.X, p.Y).OffsetFrom(surface.Evaluate(q.X, q.Y)).Length);
        }
        return movement;
    }

    private static BSplineCurve2d Line(Point2d start, Point2d end) => new(1, [start, end], LinearKnots);

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("rational_trim_bounds", "TEDTOOLKIT_RATIONAL_TRIM_SOLIDCORE_REFERENCE");
}
