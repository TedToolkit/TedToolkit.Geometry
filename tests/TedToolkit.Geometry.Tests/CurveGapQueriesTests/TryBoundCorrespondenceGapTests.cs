namespace TedToolkit.Geometry.Tests.CurveGapQueriesTests;

internal sealed class TryBoundCorrespondenceGapTests
{
    private static readonly ParameterInterval Unit = new(0, 1);

    /// <summary>Encloses an interior span missed by all five of the original stitch stations.</summary>
    [Test]
    public async Task Should_detect_a_spike_between_the_stitch_samples()
    {
        var native = (await StitchGapReference.Read())["bump"];
        var knots = new[] { 0d, 0, 1d / 16, 1d / 8, 3d / 16, 1, 1 };
        var controls = new Point3d[] { default, new(1d / 16, 0, 0), new(1d / 8, 0, 0), new(3d / 16, 0, 0), new(1, 0, 0) };
        var flat = new BSplineCurve(1, controls, knots);
        controls[2] = controls[2] with { Y = 1 };
        var bump = new BSplineCurve(1, controls, knots);
        foreach (var t in new[] { 0d, .25, .5, .75, 1 })
            await Assert.That(bump.Evaluate(t)).IsEqualTo(flat.Evaluate(t));

        await Assert.That(flat.TryBoundCorrespondenceGap(Unit, bump, Unit, out var bound)).IsTrue();
        await Assert.That(bound).IsGreaterThanOrEqualTo(1);
        await Assert.That(bound).IsEqualTo(native[0]).Within(1e-12);
        await Assert.That(bump.TryBoundDistanceToPoint(Unit, default, out var squeeze)).IsTrue();
        await Assert.That(squeeze).IsGreaterThanOrEqualTo(bump.Evaluate(.125).OffsetFrom(default).Length);
        await Assert.That(squeeze).IsLessThanOrEqualTo(native[1] + 1e-12);
        await Assert.That(bump.TryBoundDistanceToPoint(new(.125), new(.125, 0, 0), out var point)).IsTrue();
        await Assert.That(point).IsEqualTo(native[2]).Within(1e-12);
    }

    /// <summary>Encloses a rational residual without replacing its unequal weights by a polynomial.</summary>
    [Test]
    public async Task Should_enclose_rational_motion_and_prove_identity_exactly()
    {
        var native = (await StitchGapReference.Read())["rational"];
        var rational = new BSplineCurve(2, [default, new(.5, 1, 0), new(1, 0, 0)], [0, 0, 0, 1, 1, 1], [1, 2, 1]);
        var line = new LineSegment3d(default, new(1, 0, 0));
        await Assert.That(rational.TryBoundCorrespondenceGap(Unit, line, Unit, out var bound)).IsTrue();
        await Assert.That(bound).IsGreaterThanOrEqualTo(2d / 3);
        await Assert.That(bound).IsLessThanOrEqualTo(native[0]);
        for (var i = 0; i <= 128; i++)
            await Assert.That(rational.Evaluate(i / 128d).OffsetFrom(line.Evaluate(i / 128d)).Length).IsLessThanOrEqualTo(bound);
        await Assert.That(rational.TryBoundDistanceToPoint(new(.5), new(.5, 0, 0), out var middle)).IsTrue();
        await Assert.That(middle).IsEqualTo(native[1]).Within(1e-12);
        await Assert.That(rational.TryBoundCorrespondenceGap(Unit, rational, Unit, out var same)).IsTrue();
        await Assert.That(same).IsEqualTo(native[2]);
    }

    /// <summary>Pairs clipped intervals in reverse and includes the other limit at a full endpoint knot.</summary>
    [Test]
    public async Task Should_cover_reversed_subdomains_and_both_limits_at_a_break()
    {
        var native = (await StitchGapReference.Read())["reversed"];
        var forward = new LineSegment3d(default, new(1, 0, 0)).ToBSplineCurve();
        var reverse = forward.Reverse();
        var range = new ParameterInterval(.25, .75);
        await Assert.That(forward.TryBoundCorrespondenceGap(range, reverse, range, out var bound, reverseSecond: true)).IsTrue();
        await Assert.That(bound).IsLessThanOrEqualTo(native[0]);
        await Assert.That(bound).IsLessThan(1e-12);
        await Assert.That(forward.TryBoundDistanceToPoint(new(.75), default, out var end)).IsTrue();
        await Assert.That(end).IsEqualTo(native[1]).Within(1e-12);
        await Assert.That(forward.TryBoundCorrespondenceGap(new(-.1, .75), reverse, range, out _, true)).IsEqualTo(native[2] == 0);

        var jump = BSplineCurve.FromControlNet(1, [default, new(.5, 0, 0), new(.5, 3, 0), new(1, 3, 0)],
            [0, 0, .5, .5, 1, 1]);
        var left = new ParameterInterval(0, .5);
        await Assert.That(jump.TryBoundCorrespondenceGap(left, forward, left, out var jumpBound)).IsTrue();
        await Assert.That(jumpBound).IsGreaterThanOrEqualTo(3);
    }

    /// <summary>Retains subnormal distance bounds and refuses the native overflowing case.</summary>
    [Test]
    public async Task Should_keep_positive_bounds_for_tiny_distances()
    {
        var native = (await StitchGapReference.Read())["point-tiny"];
        var zero = new LineSegment3d(default, default);
        double[] sizes = [0, 1e-200, double.Epsilon, 1e300];
        for (var i = 0; i < sizes.Length; i++)
        {
            await Assert.That(zero.TryBoundDistanceToPoint(new(0), new(sizes[i], 0, 0), out var distance)).IsTrue();
            await Assert.That(distance).IsGreaterThanOrEqualTo(sizes[i]);
            await Assert.That(distance).IsLessThanOrEqualTo(native[i] * 2);
        }
        var far = new Point3d(-double.MaxValue, 0, 0);
        var constant = new LineSegment3d(far, far);
        await Assert.That(constant.TryBoundDistanceToPoint(new(0), new(double.MaxValue, 0, 0), out _)).IsEqualTo(native[4] == 0);
    }

    /// <summary>Bounds two same-frame conics using the difference in their exact coefficients.</summary>
    [Test]
    public async Task Should_certify_small_differences_in_the_planar_conic_chart()
    {
        var native = (await StitchGapReference.Read())["conic-coefficients"];
        const double delta = 1d / 8_388_608;
        ICurve3d first = new RationalConic2d(RationalConicKind.Ellipse, 2, 1);
        ICurve3d second = new RationalConic2d(RationalConicKind.Ellipse, 2 + delta, 1, new(0, delta));
        var range = new ParameterInterval(-1, 3);
        await Assert.That(first.TryBoundCorrespondenceGap(range, second, range, out var distance)).IsTrue();
        await Assert.That(distance).IsGreaterThanOrEqualTo(delta * Math.Sqrt(2));
        await Assert.That(distance).IsEqualTo(native[0]).Within(1e-18);
        await Assert.That(first.TryBoundCorrespondenceGap(range, first, range, out var same)).IsTrue();
        await Assert.That(same).IsEqualTo(native[1]);
    }
}

internal static class StitchGapReference
{
    internal static Task<IReadOnlyDictionary<string, double[]>> Read() =>
        SolidCoreReference.ReadObservations("stitch_gap_bounds", "TEDTOOLKIT_STITCH_GAP_BOUNDS_REFERENCE");
}
