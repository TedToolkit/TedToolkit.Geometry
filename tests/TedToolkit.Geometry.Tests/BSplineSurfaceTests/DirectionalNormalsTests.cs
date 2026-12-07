namespace TedToolkit.Geometry.Tests.BSplineSurfaceTests;

internal sealed class DirectionalNormalsTests
{
    private const double DiagonalWeight = 0.7071067811865475244;
    private static ReadOnlySpan<double> QuadraticKnots => [0, 0, 0, 1, 1, 1];

    [Test]
    public async Task Should_classify_a_row_using_only_the_spans_inside_the_trimmed_interval()
    {
        var native = (await ReadNative())["clipped-isocurve"];
        var points = new Point3d[12];
        for (var i = 0; i < 3; i++)
            for (var j = 0; j < 4; j++)
                points[4 * i + j] = (i, j) switch
                {
                    (0, 3) => new(1, 2, 4),
                    (0, _) => new(1, 2, 3),
                    _ => new(1 + i, 2 + j, 3 + i * j),
                };
        var surface = new BSplineSurface(2, 2, points, QuadraticKnots, [0, 0, 0, .5, 1, 1, 1]);
        var swapped = surface.SwapUV();
        ParameterInterval?[] ranges = [new(0, .5), new(.1, .4), new(.25, .75), null, new(-2, .5),
            new(.4, .1), new(.5), new(.2), new(.99, 2), new(2, 4)];
        await Assert.That(native.Length).IsEqualTo(ranges.Length);
        for (var i = 0; i < ranges.Length; i++)
        {
            var determinate = surface.TryClassifyCollapsedIsocurve(SurfaceParameterAxis.V, 0, out var collapsed, ranges[i]);
            await Assert.That(determinate ? (collapsed ? 1d : 0d) : -1).IsEqualTo(native[i]);
            var transposed = swapped.TryClassifyCollapsedIsocurve(SurfaceParameterAxis.U, 0, out var transposedCollapse, ranges[i]);
            await Assert.That(transposed).IsEqualTo(determinate);
            await Assert.That(transposedCollapse).IsEqualTo(collapsed);
        }

        var trim = surface.Extract(new Bounds2d(0, 0, 1, .5));
        await Assert.That(trim.TryClassifyCollapsedIsocurves(0, .25, out var axes)).IsTrue();
        await Assert.That(axes).IsEqualTo(SurfaceSingularDirections.V);
        await Assert.That(surface.Evaluate(0, .5)).IsEqualTo(surface.Evaluate(0, 0));
        await Assert.That(surface.Evaluate(0, 1)).IsNotEqualTo(surface.Evaluate(0, 0));
    }

    [Test]
    public async Task Should_use_the_inside_value_when_witnesses_end_at_a_discontinuous_knot()
    {
        HomogeneousPoint3d[] controls =
        [
            new(new(0, 0, 3), 1), new(new(-.01, 0, -3), -1), new(new(100, 0, 3), 1), new(new(150, 0, 3), 1),
            new(new(0, 1, 3), 1), new(new(1, 1, 3), 1), new(new(100, 1, 3), 1), new(new(150, 1, 3), 1),
        ];
        var surface = new HomogeneousBSplineSurface(1, 1, controls, [0, 0, 1, 1], [0, 0, .5, .5, 1, 1]);
        // The finite sample pair on the left cannot prove motion of one unit.
        // The right branch's value at the knot is outside this clipped interval.
        var left = surface.TryClassifyCollapsedIsocurve(SurfaceParameterAxis.V, 0, out var leftCollapsed, new(0, .5), 1);
        await Assert.That(left).IsFalse();
        await Assert.That(leftCollapsed).IsFalse();
        var whole = surface.TryClassifyCollapsedIsocurve(SurfaceParameterAxis.V, 0, out var wholeCollapsed, reach: 1);
        await Assert.That(whole).IsTrue();
        await Assert.That(wholeCollapsed).IsFalse();
        var right = surface.TryClassifyCollapsedIsocurve(SurfaceParameterAxis.V, 0, out var rightCollapsed, new(.5, 1), 51);
        await Assert.That(right).IsTrue();
        await Assert.That(rightCollapsed).IsTrue();
    }

    [Test]
    [Arguments("axis-tangent", 5, 0, 0, 0)]
    [Arguments("quadratic-cone", 0, 0, 0, 0)]
    [Arguments("translated-cone", 0, 1000, -500, 200)]
    public async Task Should_match_the_rational_quarter_turn_limits(string fixture, double height, double x, double y, double z)
    {
        var native = (await ReadNative())[fixture];
        var surface = QuarterTurn(height, new(x, y, z));
        var sample = 0;
        foreach (var v in new[] { 0d, .3, .77, 1 })
            foreach (var direction in new Vector2d[] { new(1, 0), new(1, .3), new(.5, -.2) })
            {
                var classified = surface.TryClassifyCollapsedIsocurves(0, v, out var axes);
                var evaluated = surface.TryEvaluateNormalAlong(0, v, direction, out var normal, out var order);
                await Compare(native, sample++, classified, axes, evaluated, normal, order);
                await Assert.That(axes).IsEqualTo(SurfaceSingularDirections.V);
                var want = QuarterNormal(v, cone: height == 0);
                await Assert.That(normal.Subtract(want).Length).IsLessThan(1e-10);
            }

        var regular = surface.TryEvaluateNormalAlong(.5, .3, new(.2, 1), out var at, out var leading);
        var hasAxes = surface.TryClassifyCollapsedIsocurves(.5, .3, out var regularAxes);
        await Compare(native, sample, hasAxes, regularAxes, regular, at, leading);
        await Assert.That(leading).IsEqualTo(0);
    }

    [Test]
    public async Task Should_use_the_supplied_reach_for_a_nearly_coincident_row()
    {
        var native = (await ReadNative())["approximate-cone"];
        var surface = QuarterTurn(0, new(1, 2, 3), spread: 1e-9);
        var sample = 0;
        foreach (var v in new[] { 0d, .3, 1 })
            foreach (var reach in new[] { 1e-6, 0 })
            {
                var classified = surface.TryClassifyCollapsedIsocurves(0, v, out var axes, reach);
                var evaluated = surface.TryEvaluateNormalAlong(0, v, new(1, 0), out var normal, out var order, reach);
                await Compare(native, sample++, classified, axes, evaluated, normal, order);
                await Assert.That(axes).IsEqualTo(reach > 0 ? SurfaceSingularDirections.V : SurfaceSingularDirections.None);
                if (reach > 0)
                    await Assert.That(normal.Subtract(QuarterNormal(v, cone: true)).Length).IsLessThan(1e-8);
            }
    }

    [Test]
    public async Task Should_preserve_normal_orientation_when_every_homogeneous_control_changes_sign()
    {
        var native = (await ReadNative())["negative-cone"];
        var positive = QuarterTurn(0, new(1, 2, 3));
        var net = new HomogeneousPoint3d[9];
        for (var i = 0; i < net.Length; i++)
            net[i] = HomogeneousPoint3d.FromCartesian(positive.ControlPoints[i], -positive.Weights[i]);
        var negative = new HomogeneousBSplineSurface(2, 2, net, QuadraticKnots, QuadraticKnots);
        var sample = 0;
        foreach (var v in new[] { 0d, .3, .77, 1 })
            foreach (var direction in new Vector2d[] { new(1, 0), new(1, .3), new(.5, -.2) })
            {
                var classified = negative.TryClassifyCollapsedIsocurves(0, v, out var axes);
                var evaluated = negative.TryEvaluateNormalAlong(0, v, direction, out var normal, out var order);
                await Compare(native, sample++, classified, axes, evaluated, normal, order);
                await Assert.That(normal.Subtract(QuarterNormal(v, cone: true)).Length).IsLessThan(1e-10);
            }
        var regular = negative.TryEvaluateNormalAlong(.5, .3, new(.2, 1), out var at, out var leading);
        var hasAxes = negative.TryClassifyCollapsedIsocurves(.5, .3, out var regularAxes);
        await Compare(native, sample, hasAxes, regularAxes, regular, at, leading);
    }

    [Test]
    public async Task Should_classify_signed_isocurves_and_refuse_unresolved_normals()
    {
        var observations = await ReadNative();
        var surface = SignedPole();
        var index = 0;
        foreach (var v in new[] { .3, .5 + 1e-4, .5 + 1e-9, .5, .7 })
        {
            var classified = surface.TryClassifyCollapsedIsocurves(0, v, out var axes);
            var evaluated = surface.TryEvaluateNormalAlong(0, v, new(1, 0), out var normal, out var order);
            await Compare(observations["signed-normal"], index++, classified, axes, evaluated, normal, order);
        }

        index = 0;
        foreach (var (mode, reach) in new[] { (0, 0d), (1, 0d), (1, .1), (1, 1e4), (2, 0d), (3, 0d) })
        {
            var candidate = SignedPole(mode);
            var determinate = candidate.TryClassifyCollapsedIsocurves(0, .3, out var axes, reach);
            await Assert.That(determinate ? (double)axes : -1).IsEqualTo(observations["signed-classification"][index++]);
        }
    }

    [Test]
    public async Task Should_classify_the_entire_isocurve_even_when_its_first_four_partials_vanish()
    {
        var native = (await ReadNative())["degree-five-classification"];
        var points = new Point3d[18];
        for (var i = 0; i < 3; i++)
            for (var j = 0; j < 6; j++)
                points[6 * i + j] = (i, j) switch
                {
                    (0, 5) => new(0, 0, 1),
                    (0, _) or (1, 0) => default,
                    _ => new(i, j, i * j + 1),
                };
        var surface = new BSplineSurface(2, 5, points, QuadraticKnots, [0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 1, 1]);
        for (var i = 0; i < native.Length; i++)
        {
            await Assert.That(surface.TryClassifyCollapsedIsocurves(0, .5 * i, out var axes)).IsTrue();
            await Assert.That((double)axes).IsEqualTo(native[i]);
        }
        await Assert.That(surface.Evaluate(0, 0)).IsEqualTo(default(Point3d));
        await Assert.That(surface.Evaluate(0, 1)).IsEqualTo(new Point3d(0, 0, 1));
    }

    [Test]
    public async Task Should_choose_the_knot_span_in_the_approach_direction()
    {
        Point3d[] controls = [new(-1, 0, 1), default, new(1, 0, 1), new(-1, 1, 1), default, new(1, 1, 1)];
        var surface = new BSplineSurface(1, 1, controls, [0, 0, 1, 1], [0, 0, .5, 1, 1]);
        foreach (var sign in new[] { -1d, 1d })
        {
            await Assert.That(surface.TryEvaluateNormalAlong(.3, .5, new(0, sign), out var normal, out var order)).IsTrue();
            await Assert.That(order).IsEqualTo(1);
            await Assert.That(normal.Subtract(new Vector3d(sign * DiagonalWeight, 0, -DiagonalWeight)).Length)
                .IsLessThan(1e-13);
        }
    }

    [Test]
    public async Task Should_report_invalid_queries_and_a_missing_approach_direction()
    {
        var surface = QuarterTurn(0, default);
        Action outsideDomain = () => surface.TryEvaluateNormalAlong(-1, .5, new(1, 0), out _, out _);
        Action negativeReach = () => surface.TryClassifyCollapsedIsocurves(0, .5, out _, reach: -1);
        await Assert.That(outsideDomain).Throws<ArgumentOutOfRangeException>();
        await Assert.That(negativeReach).Throws<ArgumentOutOfRangeException>();
        foreach (var direction in new Vector2d[] { default, new(double.NaN, 1) })
        {
            await Assert.That(surface.TryEvaluateNormalAlong(0, .5, direction, out var normal, out var order)).IsFalse();
            await Assert.That(order).IsEqualTo(-1);
            await Assert.That(normal).IsEqualTo(default(Vector3d));
        }
    }

    [Test]
    [Arguments("signed-pole-partials", .5 + 1e-4)]
    [Arguments("signed-pole-uncertain", .5 + 1e-9)]
    [Arguments("signed-pole-zero", .5)]
    public async Task Should_certify_partials_only_when_the_signed_weight_is_separated_from_zero(string reference, double v)
    {
        var native = (await ReadNative())[reference];
        var partials = new CertifiedSplinePartials.Partial[CertifiedSplinePartials.Count];
        var certified = CertifiedSplinePartials.TryEvaluate(SignedPole(), new(0, v), SplineKnotSide.Right,
            SplineKnotSide.Right, partials);
        await Assert.That(certified).IsEqualTo(native[0] == 1);
        if (!certified)
            return;

        await Assert.That(native.Length).IsEqualTo(1 + 4 * partials.Length);
        for (var i = 0; i < partials.Length; i++)
        {
            var k = 1 + 4 * i;
            var point = new Vector3d(native[k], native[k + 1], native[k + 2]);
            await Assert.That(partials[i].Value.ToVector().Subtract(point).Length)
                .IsLessThanOrEqualTo(partials[i].Error.ToDouble() + native[k + 3]);
        }

        // At U=0 the entire V isocurve is exactly (3,-2,5). The axial tangent
        // is the rational Bernstein quotient with W(0,v) = (2v-1)^2.
        await Assert.That(partials[0].Value.ToVector().Subtract(new(3, -2, 5)).Length).IsLessThanOrEqualTo(partials[0].Error.ToDouble());
        for (var j = 1; j <= CertifiedSplinePartials.Order; j++)
            await Assert.That(partials[j].Value.ToVector().Length).IsLessThanOrEqualTo(partials[j].Error.ToDouble());
        var rimWeight = (1 - v) * (1 - v) + Math.Sqrt(2) * v * (1 - v) + v * v;
        var apexWeight = (2 * v - 1) * (2 * v - 1);
        var tangent = partials[CertifiedSplinePartials.Index(1, 0)];
        await Assert.That(tangent.Value.ToVector().Subtract(new(0, 0, 10 * rimWeight / apexWeight)).Length)
            .IsLessThanOrEqualTo(tangent.Error.ToDouble());
    }

    private static HomogeneousBSplineSurface SignedPole(int mode = 0)
    {
        var positive = QuarterTurn(5, new(3, -2, 5));
        var controls = new HomogeneousPoint3d[9];
        for (var i = 0; i < controls.Length; i++)
            controls[i] = HomogeneousPoint3d.FromCartesian(positive.ControlPoints[i], i == 1 ? -1 : positive.Weights[i]);
        switch (mode)
        {
            case 1: controls[2] = HomogeneousPoint3d.FromCartesian(new(3.5, -2, 5)); break;
            case 2: controls[1] = new(new(1, 0, 0), 0); break;
            case 3: controls[1] = default; break;
        }
        return new(2, 2, controls, QuadraticKnots, QuadraticKnots);
    }

    private static BSplineSurface QuarterTurn(double midHeight, Point3d offset, double spread = 0)
    {
        var points = new Point3d[9];
        var weights = new double[9];
        for (var i = 0; i < 3; i++)
            for (var j = 0; j < 3; j++)
            {
                var index = 3 * i + j;
                var radius = i == 2 ? 10 : 0;
                var shift = i == 2 ? 0 : j == 1 ? -spread : spread;
                points[index] = new(offset.X + (j < 2 ? radius : 0) + shift, offset.Y + (j > 0 ? radius : 0),
                    offset.Z + (i == 2 ? 10 : i == 1 ? midHeight : 0));
                weights[index] = j == 1 ? DiagonalWeight : 1;
            }
        return new(2, 2, points, QuadraticKnots, QuadraticKnots, weights);
    }

    private static Vector3d QuarterNormal(double v, bool cone)
    {
        var mid = 2 * DiagonalWeight * v * (1 - v);
        var x = (1 - v) * (1 - v) + mid;
        var y = v * v + mid;
        var length = double.Hypot(x, y);
        var normal = new Vector3d(-x / length, -y / length, 0);
        return cone ? new(normal.X * DiagonalWeight, normal.Y * DiagonalWeight, DiagonalWeight) : normal;
    }

    private static async Task Compare(double[] native, int sample, bool classified, SurfaceSingularDirections axes,
        bool evaluated, Vector3d normal, int order)
    {
        var i = 5 * sample;
        await Assert.That(classified ? (double)axes : -1).IsEqualTo(native[i]);
        await Assert.That(evaluated).IsEqualTo(native[i + 1] >= 0);
        await Assert.That((double)order).IsEqualTo(native[i + 1]);
        var expected = new Vector3d(native[i + 2], native[i + 3], native[i + 4]);
        await Assert.That(normal.Subtract(expected).Length).IsLessThan(1e-9);
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("corner_normals", "TEDTOOLKIT_CORNER_NORMALS_SOLIDCORE_REFERENCE");
}
