namespace TedToolkit.Geometry.Tests;

internal sealed class ProjectedDistanceBoundsTests
{
    private static readonly Bounds2d Unit = new(0, 0, 1, 1);
    private static readonly Vector3d Z = new(0, 0, 1);

    [Test]
    [Arguments("hidden-tight", 1.4142135623731238)]
    [Arguments("hidden-too-small", 1.4)]
    [Arguments("hidden-clipped", 1.07)]
    [Arguments("zero-view", 0)]
    public async Task Should_prove_hidden_peaks_over_the_entire_requested_rectangle(string name, double bound)
    {
        var native = await Native();
        var surface = Peak();
        var domain = name == "hidden-clipped" ? new Bounds2d(0, 0, .25, .25) : Unit;
        var normal = name == "zero-view" ? default : Z;
        var accepted = surface.IsProjectedDistanceBounded(default, normal, bound, domain);
        await Assert.That(accepted).IsEqualTo(native[name].Single() == 1);

        // The center's actual value exceeds the proposed low bound even though every corner is zero.
        if (name == "hidden-too-small")
        {
            await Assert.That(surface.Evaluate(0, 0)).IsEqualTo(default(Point3d));
            await Assert.That(surface.Evaluate(1, 1)).IsEqualTo(default(Point3d));
            var peak = surface.Evaluate(.5, .5);
            await Assert.That(double.Hypot(peak.X, peak.Y)).IsGreaterThan(bound);
        }
    }

    [Test]
    [Arguments("first-span", 3.01)]
    [Arguments("second-span", 8.01)]
    [Arguments("insufficient-span-bound", 7.99)]
    [Arguments("exact-attained", 1)]
    public async Task Should_handle_non_bezier_spans_and_unresolved_equalities(string name, double bound)
    {
        var native = await Native();
        var surface = name == "exact-attained"
            ? Strip(1, [0, 1], [0, 0, 1, 1])
            : Strip(2, [0, 2, 4, 8], [0, 0, 0, .5, 1, 1, 1]);
        var domain = name == "first-span" ? new Bounds2d(0, 0, .5, 1) : Unit;
        await Assert.That(surface.IsProjectedDistanceBounded(default, Z, bound, domain)).IsEqualTo(native[name].Single() == 1);
        if (name == "exact-attained")
            await Assert.That(surface.IsProjectedDistanceBounded(default, Z, bound + 1e-12, domain)).IsTrue();
    }

    [Test]
    [Arguments("rational-scaled-view", 1, 8.000000000001)]
    [Arguments("rational-scaled-homogeneous", 3, 8.000000000001)]
    [Arguments("rational-too-small", 1, 7.99)]
    [Arguments("nonpositive-weight", 1, 10)]
    public async Task Should_respect_weight_sign_and_the_squared_view_scale(string name, double scale, double bound)
    {
        var native = await Native();
        var corner = name == "nonpositive-weight" ? -scale : scale;
        var homogeneous = new HomogeneousBSplineSurface(1, 1,
            [new(default, corner), new(new(0, 2 * scale, 0), scale), new(new(2 * scale, 0, 0), 2 * scale),
                new(new(2 * scale, 2 * scale, 0), 2 * scale)], [0, 0, 1, 1], [0, 0, 1, 1]);
        var axis = name == "nonpositive-weight" ? Z : Z.Scale(2);
        var expected = native[name].Single() == 1;
        await Assert.That(homogeneous.IsProjectedDistanceBounded(default, axis, bound)).IsEqualTo(expected);
        if (corner > 0)
        {
            var cartesian = new BSplineSurface(1, 1, [default, new(0, 2, 0), new(1, 0, 0), new(1, 1, 0)],
                [0, 0, 1, 1], [0, 0, 1, 1], [scale, scale, 2 * scale, 2 * scale]);
            await Assert.That(cartesian.IsProjectedDistanceBounded(default, axis, bound)).IsEqualTo(expected);
        }
    }

    [Test]
    [Arguments("upper-jump", 0, .5, 2)]
    [Arguments("interior-jump", 0, 1, 101)]
    [Arguments("starts-on-jump", .5, 1, 101)]
    public async Task Should_respect_the_right_valued_boundary_of_a_full_knot_break(string name, double first, double last, double bound)
    {
        var native = await Native();
        var controls = new[] { 0d, 1, 100, 100 }
            .SelectMany(value => Enumerable.Repeat(new HomogeneousPoint3d(new(value, 0, 0), 1), 2)).ToArray();
        var surface = new HomogeneousBSplineSurface(1, 1, controls, [0, 0, .5, .5, 1, 1], [0, 0, 1, 1]);
        var domain = new Bounds2d(first, 0, last, 1);
        await Assert.That(surface.IsProjectedDistanceBounded(default, Z, bound, domain)).IsEqualTo(native[name].Single() == 1);
    }

    [Test]
    [Arguments("degree-eight", 8)]
    [Arguments("degree-nine", 9)]
    public async Task Should_enforce_the_native_degree_limit(string name, int degree)
    {
        var native = await Native();
        var count = degree + 1;
        var knots = new double[count * 2];
        knots.AsSpan(count).Fill(1);
        var points = new Point3d[count * count];
        for (var i = 0; i < points.Length; i++)
            points[i] = new((double)(i / count) / degree, (double)(i % count) / degree, 0);
        var surface = new BSplineSurface(degree, degree, points, knots, knots);
        await Assert.That(surface.IsProjectedDistanceBounded(default, Z, 2)).IsEqualTo(native[name].Single() == 1);
    }

    [Test]
    [Arguments("sphere", .8605551275464095)]
    [Arguments("sphere-band", .8435180406909434)]
    public async Task Should_certify_the_native_rational_sphere_and_truncated_band(string name, double bound)
    {
        var native = await Native();
        var surface = ReadNativeNet(native[$"{name}-net"]);
        var query = new Point3d(.2, .3, 2);
        await Assert.That(surface.IsProjectedDistanceBounded(query, Z, bound, Unit)).IsEqualTo(native[name].Single() == 1);
        var found = 0d;
        for (var i = 0; i <= 24; i++)
        for (var j = 0; j <= 24; j++)
        {
            var point = surface.Evaluate(i / 24d, j / 24d);
            found = Math.Max(found, double.Hypot(point.X - query.X, point.Y - query.Y));
        }
        await Assert.That(found).IsLessThanOrEqualTo(bound);
        await Assert.That(found).IsGreaterThan(bound - .05);
    }

    [Test]
    public async Task Should_decline_invalid_inputs_and_honor_cancellation()
    {
        var surface = Peak();
        await Assert.That(surface.IsProjectedDistanceBounded(default, Z, -1)).IsFalse();
        await Assert.That(surface.IsProjectedDistanceBounded(default, Z, 2, new(-.1, 0, 1, 1))).IsFalse();
        await Assert.That(surface.IsProjectedDistanceBounded(default, Z, 2, new(0, 0, 1, 0))).IsFalse();
        await Assert.That(surface.IsProjectedDistanceBounded(default, new(double.NaN, 0, 1), 2)).IsFalse();
        await Assert.That(() => surface.IsProjectedDistanceBounded(default, Z, 2, cancellationToken: new(true)))
            .Throws<OperationCanceledException>();
    }

    private static BSplineSurface Peak() => new(2, 2,
        [default, new(0, 2, 0), default, new(2, 0, 0), new(2, 2, 0), new(2, 0, 0), default, new(0, 2, 0), default],
        [0, 0, 0, 1, 1, 1], [0, 0, 0, 1, 1, 1]);

    private static BSplineSurface Strip(int degree, double[] x, double[] knots) => new(degree, 1,
        x.SelectMany(value => new[] { new Point3d(value, 0, 0), new Point3d(value, 0, 0) }).ToArray(),
        knots, [0, 0, 1, 1]);

    private static HomogeneousBSplineSurface ReadNativeNet(double[] row)
    {
        var degreeU = (int)row[0];
        var degreeV = (int)row[1];
        var countU = (int)row[2];
        var countV = (int)row[3];
        var start = 4 + countU + countV;
        var controls = new HomogeneousPoint3d[(row.Length - start) / 4];
        for (var i = 0; i < controls.Length; i++)
        {
            var j = start + 4 * i;
            controls[i] = new(new(row[j], row[j + 1], row[j + 2]), row[j + 3]);
        }
        return new(degreeU, degreeV, controls, row.AsSpan(4, countU), row.AsSpan(4 + countU, countV));
    }

    private static Task<IReadOnlyDictionary<string, double[]>> Native() =>
        SolidCoreReference.ReadObservations("projected_residual", "TEDTOOLKIT_PROJECTED_RESIDUAL_REFERENCE");
}
