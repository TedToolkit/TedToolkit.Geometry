namespace TedToolkit.Geometry.Tests.BSplineCurveTests;

internal sealed class SplineTrimTests
{
    /// <summary>Replays parameter snapping and shape checks through the projected rational spline entry point.</summary>
    [Test]
    [Arguments("snap-lower-bound", -5e-11, .75, 16d, false)]
    [Arguments("snap-upper-bound", .2, 1 + 1e-10, 16d, false)]
    [Arguments("snap-tight-knot", .5 - 1e-11, .75, 16d, false)]
    [Arguments("snap-retain-short-domain", .5 - 4e-11, .5 + 4e-11, 16d, false)]
    [Arguments("snap-covered", -1d, 2d, 16d, false)]
    [Arguments("pole-from-left-keep-head", .5 - 1e-8, .9, 16d, false)]
    [Arguments("pole-from-left-keep-tail", .1, .5 - 1e-8, 16d, false)]
    [Arguments("pole-from-right-keep-head", .5 + 1e-8, .9, 16d, false)]
    [Arguments("pole-from-right-keep-tail", .1, .5 + 1e-8, 16d, false)]
    [Arguments("keep-rational-head", .5 - 1e-7, .9, 16d, false)]
    [Arguments("keep-rational-tail", .1, .5 + 1e-7, 16d, false)]
    [Arguments("pole-to-nearer-knot", .5 + 1.5e-9, .9, 16d, true)]
    [Arguments("pole-after-short-span", .5 + 3e-9, .9, 16d, true)]
    [Arguments("pole-on-tiny-curve", .48, .9, 1e-6, false)]
    public async Task Should_match_native_projected_curve_trim(string name, double min, double max, double radius, bool insert)
    {
        var expected = (await ReadReference())[name];
        var spline = CreateHalfCircle(radius);
        if (insert)
            spline = spline.InsertKnot(.5 + 2e-9);
        var projection = PlaneProjection3d.Parallel(new(0, 0, 1), new(0, 0, 1));
        var original = new ProjectedCurve3d(spline, projection);
        var request = new ParameterInterval(min, max);
        var effective = original.GetTrimInterval(request);
        var nativeDomain = new ParameterInterval(expected[4], expected[5]);
        if (name == "snap-covered")
            await Assert.That(new ParameterInterval(expected[0], expected[1])).IsEqualTo(request);
        else
            await Assert.That(effective).IsEqualTo(new ParameterInterval(expected[0], expected[1]));
        await Assert.That(effective).IsEqualTo(nativeDomain);
        await Assert.That(original.DomainStart).IsEqualTo(expected[2]);
        await Assert.That(original.DomainEnd).IsEqualTo(expected[3]);
        var trimmed = original.Trim(request);
        await Assert.That(trimmed.Projection).IsEqualTo(projection);
        await Assert.That(new ParameterInterval(trimmed.DomainStart, trimmed.DomainEnd)).IsEqualTo(nativeDomain);
        await Assert.That(trimmed.GetSourceKnots().Length).IsEqualTo((int)expected[6]);
        await Assert.That(ReferenceEquals(original, trimmed)).IsEqualTo(name == "snap-covered");
        await CompareSamples(trimmed, nativeDomain, expected, 7);
        // A retained rational short span keeps the original circle as well as its trim parameters.
        if (name.StartsWith("keep-rational", StringComparison.Ordinal))
            for (var i = 0; i <= 8; i++)
            {
                var point = trimmed.Evaluate(double.Lerp(effective.Min, effective.Max, i / 8d));
                await Assert.That(double.Hypot(point.X, point.Y)).IsEqualTo(radius).Within(1e-12);
            }
    }

    /// <summary>Rejects a bad endpoint or a trim whose requested width collapses at the tolerance floor.</summary>
    [Test]
    [Arguments("outside-below", -1e-6, .9)]
    [Arguments("outside-above", .1, 1 + 1e-6)]
    [Arguments("collapsed", .5 - 1e-13, .5 + 1e-13)]
    public async Task Should_refuse_the_same_invalid_intervals_as_native(string name, double min, double max)
    {
        await Assert.That((await ReadReference())[name][0]).IsEqualTo(0);
        var source = CreateHalfCircle(16);
        var interval = new ParameterInterval(min, max);
        await Assert.That(() => source.GetTrimInterval(interval)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => source.Trim(interval)).Throws<ArgumentOutOfRangeException>();
    }

    /// <summary>Compares model-space cleanup and the UV-span preservation switch with the pinned implementation.</summary>
    [Test]
    [Arguments("polynomial-head", true, 1e-8, 1e-5, false, false)]
    [Arguments("polynomial-tail", false, 1e-8, 1e-5, false, false)]
    [Arguments("polynomial-tight-zone", true, 1e-8, 1e-9, false, false)]
    [Arguments("uv-default", true, 5e-8, 1e-5, true, false)]
    [Arguments("uv-preserved-head", true, 5e-8, 1e-5, true, true)]
    [Arguments("uv-preserved-tail", false, 5e-8, 1e-5, true, true)]
    [Arguments("uv-preserved-pole", true, 1e-8, 1e-5, true, true)]
    public async Task Should_match_native_cleanup_and_preservation(string name, bool head, double gap, double zone,
        bool uv, bool preserve)
    {
        var expected = (await ReadReference())[name];
        var source = new BSplineCurve(2, [default, new(10, 20, 0), new(30, 30, 0), new(40, 10, 0), new(60, 0, 0)],
            [0, 0, 0, .5, .5, 1, 1, 1]);
        var interval = head ? new ParameterInterval(.5 - gap, .9) : new(.1, .5 + gap);
        BSplineCurve trimmed;
        if (uv)
        {
            var surface = new BSplineSurface(1, 1, [default, new(0, 40, 0), new(60, 0, 0), new(60, 40, 0)],
                [0, 0, 60, 60], [0, 0, 40, 40]);
            var trace = new CurveOnSurface(surface, source);
            await Assert.That(trace.GetTrimInterval(interval, zone)).IsEqualTo(interval);
            trimmed = trace.Trim(interval, zone, preserve).ParameterCurve;
        }
        else
        {
            await Assert.That(source.GetTrimInterval(interval, zone)).IsEqualTo(interval);
            trimmed = source.Trim(interval, zone);
        }
        var nativeDomain = new ParameterInterval(expected[0], expected[1]);
        await Assert.That(new ParameterInterval(trimmed.DomainStart, trimmed.DomainEnd)).IsEqualTo(nativeDomain);
        await Assert.That(trimmed.Knots.ToArray().Distinct().Count()).IsEqualTo((int)expected[2]);
        await CompareSamples(trimmed, nativeDomain, expected, 3);
    }

    /// <summary>Checks standalone span discovery and cleanup at both ends, in the interior, and in combination.</summary>
    [Test]
    [Arguments("remove-head")]
    [Arguments("remove-tail")]
    [Arguments("remove-interior")]
    [Arguments("remove-multiple")]
    public async Task Should_match_native_degenerate_interval_removal(string name)
    {
        var expected = (await ReadReference())[name];
        double[] x = name switch
        {
            "remove-head" => [0, 1e-6, 1, 2],
            "remove-tail" => [0, 1, 2, 2 + 2e-6],
            "remove-interior" => [0, 1, 1 + 2e-6, 2],
            _ => [0, 1e-6, 1, 1 + 2e-6, 2, 2 + 1e-6],
        };
        double[] knots = [0, .. Enumerable.Range(0, x.Length).Select(i => (double)i / (x.Length - 1)), 1];
        var source = new BSplineCurve(1, Array.ConvertAll(x, v => new Point3d(v, 0, 0)), knots);
        var spans = source.GetDegenerateSpans(1e-5);
        await Assert.That(spans.Length).IsEqualTo((int)expected[0]);
        var (reduced, removed) = source.RemoveDegenerateSpans(1e-5);
        await Assert.That(removed).IsEqualTo((int)expected[1]);
        var retainedKnots = reduced.Knots.ToArray().Distinct().ToArray();
        await Assert.That(retainedKnots.Length).IsEqualTo((int)expected[2]);
        for (var i = 0; i < retainedKnots.Length; i++)
            await Assert.That(retainedKnots[i]).IsEqualTo(expected[3 + i]).Within(2e-12);
        for (var i = 0; i <= 4; i++)
            await Assert.That(reduced.Evaluate(i / 4d).X).IsEqualTo(expected[3 + retainedKnots.Length + i]).Within(2e-12);
        await Assert.That(reduced.Evaluate(0)).IsEqualTo(source.Evaluate(0));
        await Assert.That(reduced.Evaluate(1)).IsEqualTo(source.Evaluate(1));
    }

    /// <summary>A short span before a full-multiplicity break keeps its independent homogeneous limit.</summary>
    [Test]
    public async Task Should_keep_a_full_break_when_a_signed_span_is_trimmed()
    {
        var original = new HomogeneousBSplineCurve(1,
            [new(new(-1, 0, 0), -1), new(new(-1.000001, 0, 0), -1), new(new(8, 0, 0), 1), new(new(10, 0, 0), 1)],
            [0, 0, .5, .5, 1, 1]);
        var request = new ParameterInterval(.5 - 1e-8, .9);
        await Assert.That(original.GetTrimInterval(request)).IsEqualTo(request);
        var trimmed = original.Trim(request);
        await Assert.That(trimmed.Evaluate(.5, SplineKnotSide.Left).X).IsEqualTo(1.000001);
        await Assert.That(trimmed.Evaluate(.5, SplineKnotSide.Right).X).IsEqualTo(8);
        await Assert.That(trimmed.ControlPoints[0].Weight).IsEqualTo(-1);
        await Assert.That(trimmed.ControlPoints[^1].Weight).IsEqualTo(1);
    }

    private static BSplineCurve CreateHalfCircle(double radius) =>
        new(2, [new(radius, 0, 0), new(radius, radius, 0), new(0, radius, 0), new(-radius, radius, 0), new(-radius, 0, 0)],
            [0, 0, 0, .5, .5, 1, 1, 1], [1, Math.Sqrt(.5), 1, Math.Sqrt(.5), 1]);

    private static async Task CompareSamples(ICurve3d curve, ParameterInterval domain, double[] expected, int offset)
    {
        for (var i = 0; i < 3; i++)
        {
            var sample = curve.Evaluate(double.Lerp(domain.Min, domain.Max, i / 2d));
            await Assert.That(sample.X).IsEqualTo(expected[offset + 3 * i]).Within(5e-12);
            await Assert.That(sample.Y).IsEqualTo(expected[offset + 3 * i + 1]).Within(5e-12);
            await Assert.That(sample.Z).IsEqualTo(expected[offset + 3 * i + 2]).Within(5e-12);
        }
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadReference() =>
        SolidCoreReference.ReadObservations("spline_trim", "TEDTOOLKIT_SPLINE_TRIM_REFERENCE");
}
