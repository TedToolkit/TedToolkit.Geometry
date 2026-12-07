namespace TedToolkit.Geometry.Tests;

internal sealed class TryGetTightBoundsTests
{
    /// <summary>Compares each box side with the pinned turning-point search on the same interval.</summary>
    [Test]
    [Arguments("polynomial", 0d, 1d)]
    [Arguments("rational", 0d, 1d)]
    [Arguments("clipped", .125, .375)]
    [Arguments("point", .25, .25)]
    [Arguments("hermite", 0d, 1d)]
    public async Task Should_enclose_pinned_extrema(string scenario, double min, double max)
    {
        ICurve3d curve = scenario == "hermite"
            ? new HermiteCurve3d(default, new(1e-7, 3, 4), new(1e-7, 4, 0), new(1e-7, 3, -4))
            : new BSplineCurve(2, [default, new(.5e-7, 0, 1), new(1e-7, 0, 0)], [0, 0, 0, 1, 1, 1],
                scenario is "rational" or "clipped" ? [1, 2, 1] : []);
        const double tolerance = 1e-11;
        var interval = new ParameterInterval(min, max);
        var native = (await CurvatureSampleReference.Read())[$"curve-tight-box-{scenario}"];
        await Assert.That(curve.TryGetTightBounds(interval, tolerance, out var bounds)).IsTrue();
        double[] actual = [bounds.Min.X, bounds.Min.Y, bounds.Min.Z, bounds.Max.X, bounds.Max.Y, bounds.Max.Z];
        for (var i = 0; i < actual.Length; i++)
            await Assert.That(actual[i]).IsEqualTo(native[i]).Within(tolerance);

        var allEnclosed = true;
        for (var i = 0; i <= 256; i++)
            allEnclosed &= bounds.Contains(curve.Evaluate(interval.Evaluate(i / 256d)), 2e-15);
        await Assert.That(allEnclosed).IsTrue();
        if (scenario is "polynomial" or "rational" or "hermite")
        {
            var peak = scenario switch { "polynomial" => .5, "rational" => 2d / 3, _ => 1d };
            await Assert.That(bounds.Max.Z >= peak).IsTrue();
        }
    }

    /// <summary>Checks the limits of both Bézier spans at a fully repeated knot.</summary>
    [Test]
    public async Task Should_include_the_one_sided_limits_inside_the_interval()
    {
        var curve = BSplineCurve.FromControlNet(1, [new(0, 0, 0), new(1, 0, 8), new(1, 0, -3), new(2, 0, 0)],
            [0, 0, 1, 1, 2, 2]);
        await Assert.That(curve.TryGetTightBounds(new(.9, 1.1), 1e-12, out var both)).IsTrue();
        await Assert.That(both.Min.Z).IsEqualTo(-3d).Within(1e-12);
        await Assert.That(both.Max.Z).IsEqualTo(8d).Within(1e-12);

        await Assert.That(curve.TryGetTightBounds(new(1), 1e-12, out var point)).IsTrue();
        await Assert.That(point.Min.Z).IsEqualTo(-3d).Within(1e-12);
        await Assert.That(point.Max.Z).IsEqualTo(-3d).Within(1e-12);
    }

    /// <summary>Checks that invalid, canceled, and below-rounding requests do not produce a box.</summary>
    [Test]
    public async Task Should_report_refused_and_canceled_searches()
    {
        var curve = new BSplineCurve(2, [default, new(0, 0, 1), new(0, 0, 0)], [0, 0, 0, 1, 1, 1], [1, 2, 1]);
        await Assert.That(curve.TryGetTightBounds(new(.25), double.Epsilon, out var refused)).IsFalse();
        await Assert.That(refused.IsInitial).IsTrue();
        Action invalid = () => curve.TryGetTightBounds(new(-1, 1), 1e-12, out _);
        await Assert.That(invalid).Throws<ArgumentOutOfRangeException>();
        Action canceled = () => curve.TryGetTightBounds(new(0, 1), 1e-12, out _, new CancellationToken(true));
        await Assert.That(canceled).Throws<OperationCanceledException>();
    }

    /// <summary>Replays the native end-span extrema, including an exterior rational net with a negative control weight.</summary>
    [Test]
    [Arguments("extension", 0d, 2d)]
    [Arguments("extension-only", 1.125, 1.75)]
    [Arguments("extension-left", -1d, 1d)]
    [Arguments("extension-circle", 0d, 20d)]
    [Arguments("extension-rational", 0d, 4d)]
    [Arguments("extension-before-pole", 0d, 1.2)]
    [Arguments("extension-hermite", 0d, 2d)]
    public async Task Should_enclose_the_continued_end_spans(string scenario, double min, double max)
    {
        ReadOnlySpan<double> knots = [0, 0, 0, 1, 1, 1];
        var theta = Math.PI / 8;
        var diagonal = Math.Sqrt(.5);
        ICurve3d curve = scenario switch
        {
            "extension-left" => new BSplineCurve(2, [new(2, 0, 1.2), new(1, 0, 1), default], knots),
            "extension-circle" => new BSplineCurve(2, [new(1, 0, 0), new(1, Math.Tan(theta), 0), new(diagonal, diagonal, 0)],
                knots, [1, Math.Cos(theta), 1]).ToHomogeneousCurve(),
            "extension-rational" => new BSplineCurve(2, [default, new(1, 0, 1), new(2, 0, 0)], knots, [1, .5, .3]),
            "extension-before-pole" => CreatePoleCurve(),
            "extension-hermite" => new HermiteCurve3d(default, new(2, 0, 2), new(2, 0, 1.2), new(2, 0, .4)),
            _ => new BSplineCurve(2, [default, new(1, 0, 1), new(2, 0, 1.2)], knots),
        };
        var native = (await CurvatureSampleReference.Read())[$"curve-tight-box-{scenario}"];
        const double tolerance = 2e-9;
        await Assert.That(curve.TryGetTightBounds(new(min, max), tolerance, out var bounds, continueEndSpans: true)).IsTrue();
        double[] actual = [bounds.Min.X, bounds.Min.Y, bounds.Min.Z, bounds.Max.X, bounds.Max.Y, bounds.Max.Z];
        for (var i = 0; i < actual.Length; i++)
            await Assert.That(actual[i]).IsEqualTo(native[i]).Within(tolerance);

        if (scenario == "extension-rational")
            await Assert.That(bounds.Min.Z <= -10.47722557505166).IsTrue();
        if (scenario == "extension-circle")
        {
            await Assert.That(bounds.Min.X <= -1 + 2e-15).IsTrue();
            await Assert.That(bounds.Max.Y >= 1 - 2e-15).IsTrue();
        }
    }

    /// <summary>Refuses both an interval through a weight zero and an interval separated from the active span by that zero.</summary>
    [Test]
    public async Task Should_refuse_a_continuation_through_a_weight_pole()
    {
        var curve = CreatePoleCurve();
        var native = (await CurvatureSampleReference.Read())["curve-tight-box-extension-pole"];
        await Assert.That(curve.TryGetTightBounds(new(0, 2), 1e-9, out var bounds, continueEndSpans: true))
            .IsEqualTo(native[0] == 0);
        await Assert.That(bounds.IsInitial).IsTrue();
        await Assert.That(curve.TryGetTightBounds(new(1.5, 2), 1e-9, out _, continueEndSpans: true)).IsFalse();
    }

    private static BSplineCurve CreatePoleCurve() =>
        new(2, [default, new(1, 0, 1), new(2, 0, 0)], [0, 0, 0, 1, 1, 1], [1, 3, 1]);
}
