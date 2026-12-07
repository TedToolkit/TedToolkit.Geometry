namespace TedToolkit.Geometry.Tests;

internal sealed class CertifiedDeviationTests
{
    /// <summary>Checks a mismatched knot partition, a common degree, and translation of the local frame.</summary>
    [Test]
    public async Task Should_bound_the_difference_over_every_common_span()
    {
        var polyline = new BSplineCurve(1, [default, new(2, 3, 0), new(4, 0, 0)], [2, 2, 5, 8, 8]);
        var line = new BSplineCurve(1, [default, new(4, 0, 0)], [2, 2, 8, 8]);
        var cubic = new BSplineCurve(3, [default, new(4d / 3, 0, 0), new(8d / 3, 0, 0), new(4, 0, 0)], [2, 2, 2, 2, 8, 8, 8, 8]);
        var shift = Math.ScaleB(1, 44);
        var offsetA = new BSplineCurve(1, [new(shift, -shift, shift), new(shift + 2, -shift + 3, shift), new(shift + 4, -shift, shift)],
            polyline.Knots);
        var offsetB = new BSplineCurve(1, [new(shift, -shift, shift), new(shift + 4, -shift, shift)], line.Knots);
        var expected = await ReadNative();

        foreach (var (name, first, second) in new[] { ("linear", polyline, line), ("elevated", polyline, cubic), ("translated", offsetA, offsetB) })
        {
            var bound = first.GetCertifiedDeviationBound(second);
            await Assert.That(bound).IsEqualTo(expected[$"bound-{name}"].Single()).Within(2e-14);
            await Assert.That(bound).IsGreaterThanOrEqualTo(3d);
        }
        await Assert.That(offsetA.GetCertifiedDeviationBound(offsetB)).IsEqualTo(polyline.GetCertifiedDeviationBound(line));
    }

    /// <summary>Checks that an offset is enclosed even when every squared component would underflow.</summary>
    [Test]
    [Arguments(4d, "thin")]
    [Arguments(4e-309, "subnormal")]
    public async Task Should_keep_a_subnormal_gap_in_the_bound(double width, string name)
    {
        const double offset = 1e-309;
        var a = new BSplineCurve(1, [default, new(width, 0, 0)], [2, 2, 8, 8]);
        var b = new BSplineCurve(1, [new(0, offset, 0), new(width, offset, 0)], [2, 2, 8, 8]);
        var bound = a.GetCertifiedDeviationBound(b);
        var native = (await ReadNative())[$"bound-{name}"].Single();
        await Assert.That(bound).IsGreaterThanOrEqualTo(offset);
        await Assert.That(Math.Abs(bound - native)).IsLessThanOrEqualTo(native * 1e-10);
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("geometric_queries", "TEDTOOLKIT_GEOMETRIC_QUERIES_REFERENCE");
}
