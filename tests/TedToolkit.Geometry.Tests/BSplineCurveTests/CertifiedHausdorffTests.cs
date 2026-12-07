namespace TedToolkit.Geometry.Tests;

internal sealed class CertifiedHausdorffTests
{
    /// <summary>Checks both directions of the interval bound and the native treatment of unmatched pieces.</summary>
    [Test]
    [Arguments("return")]
    [Arguments("return-reverse")]
    [Arguments("both")]
    [Arguments("contained")]
    [Arguments("same")]
    [Arguments("short")]
    [Arguments("left")]
    public async Task Should_bound_every_piece_inside_both_trimmed_curves(string name)
    {
        var returning = new BSplineCurve(1, [new(-2, 0, 0), new(-1, 0, 0), default, new(6, 0, 0), new(.1, 0, 0)],
            [0, 0, .25, .5, .75, 1, 1]);
        var line = new BSplineCurve(1, [default, new(1, 0, 0)], [0, 0, 1, 1]);
        var offset = new BSplineCurve(1, [new(-.25, 2, 0), new(.75, 2, 0)], [-.25, -.25, .75, .75]);
        var cubic = line.ElevateDegree(3);
        var shortEnd = 1 - 4 * (double.BitIncrement(1) - 1);
        var shorter = new BSplineCurve(1, [default, new(1, 0, 0)], [0, 0, shortEnd, shortEnd]);
        var unit = new ParameterInterval(0, 1);
        (BSplineCurve A, ParameterInterval IntervalA, BSplineCurve B, ParameterInterval IntervalB) sample = name switch
        {
            "return" => (returning, unit, returning, new(0, .5)),
            "return-reverse" => (returning, new(0, .5), returning, unit),
            "both" => (line, new(.2, .85), offset, new(-.1, .6)),
            "contained" => (line, new(.2, .8), cubic, new(.25, .75)),
            "short" => (line, unit, shorter, new(0, shortEnd)),
            "left" => (returning, unit, returning, new(.5, 1)),
            _ => (line, unit, cubic, unit),
        };
        var (a, intervalA, b, intervalB) = sample;
        var native = (await ReadNative())[$"hausdorff-{name}"].Single();
        var bound = a.GetCertifiedHausdorffBound(b, intervalA, intervalB);

        await Assert.That(bound).IsEqualTo(native).Within(2e-13);
        if (name is "return" or "return-reverse")
            await Assert.That(bound).IsGreaterThanOrEqualTo(6d);
        if (name == "same")
            await Assert.That(bound).IsEqualTo(a.GetCertifiedDeviationBound(b));
        foreach (var (first, firstRange, second, secondRange) in new[] { sample, (b, intervalB, a, intervalA) })
            for (var i = 0; i <= 40; i++)
            {
                var t = i == 40 ? firstRange.Max : firstRange.Min + firstRange.Length * i / 40;
                var gap = first.Evaluate(t).OffsetFrom(second.Evaluate(secondRange.Clamp(t))).Length;
                await Assert.That(gap).IsLessThanOrEqualTo(bound);
            }
    }

    /// <summary>Checks rejection of zero-length overlap and intervals outside the curve domains.</summary>
    [Test]
    public async Task Should_refuse_invalid_intervals()
    {
        var line = new BSplineCurve(1, [default, new(1, 0, 0)], [0, 0, 1, 1]);
        var native = (await ReadNative())["hausdorff-invalid"];
        await Assert.That(native.All(value => value == 1)).IsTrue();
        Action touching = () => line.GetCertifiedHausdorffBound(line, new(0, .5), new(.5, 1));
        Action reversed = () => line.GetCertifiedHausdorffBound(line, ParameterInterval.FromEndpoints(.6, .4), new(0, 1));
        Action outside = () => line.GetCertifiedHausdorffBound(line, new(0, 1.5), new(0, 1));
        Action nonfinite = () => line.GetCertifiedHausdorffBound(line, new(0, double.NaN), new(0, 1));
        await Assert.That(touching).Throws<ArgumentException>();
        await Assert.That(reversed).Throws<ArgumentOutOfRangeException>();
        await Assert.That(outside).Throws<ArgumentOutOfRangeException>();
        await Assert.That(nonfinite).Throws<ArgumentOutOfRangeException>();
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("geometric_queries", "TEDTOOLKIT_GEOMETRIC_QUERIES_REFERENCE");
}
