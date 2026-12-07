namespace TedToolkit.Geometry.Tests;

internal sealed class GetMaximumNormalAngleTests
{
    /// <summary>Verifies that changing the normal sense leaves the folded angle unchanged.</summary>
    [Test]
    [Arguments("tilted", false)]
    [Arguments("opposed", true)]
    public async Task Should_match_the_native_folded_angle(string name, bool reversed)
    {
        var first = SeamContinuityReference.PlaneFace();
        var second = SeamContinuityReference.PlaneFace(tilted: true);
        var angle = SeamContinuityQueries.GetMaximumNormalAngle(SeamReportReference.Line, new(0, 1), (first, false), (second, reversed));
        await SeamReportReference.CheckAngle(name, angle);
    }

    /// <summary>Verifies that the dedicated start and end grids capture peaks between whole-span stations.</summary>
    [Test]
    [Arguments("start", .0052, .0061, .0072)]
    [Arguments("end", .9928, .9939, .9948)]
    public async Task Should_measure_an_endpoint_peak_the_whole_span_grid_misses(string name, double a, double b, double c)
    {
        var first = (SeamContinuityReference.PlaneFace(), false);
        var second = (Ridge(a, b, c), false);
        var line = SeamReportReference.Line;
        var span = new ParameterInterval(0, 1);
        var coarse = SeamContinuityQueries.Sample(line, span, first, second, 257);
        await Assert.That(coarse.Max(sample => sample.Measure.NormalAngleRadians)).IsEqualTo(0d).Within(5e-8);
        await SeamReportReference.CheckAngle(name, SeamContinuityQueries.GetMaximumNormalAngle(line, span, first, second));
    }

    /// <summary>Verifies the minimum usable-station count with a partly perpendicular guide.</summary>
    [Test]
    [Arguments("minimum-count", .502)]
    [Arguments("insufficient", .506)]
    public async Task Should_distinguish_the_minimum_count_from_one_station_short(string name, double change)
    {
        var guide = new BSplineCurve(1, [default, new(0, 0, .1), new(0, 1, .1)], [0, 0, change, 1, 1]);
        var face = (SeamContinuityReference.PlaneFace(), false);
        var angle = SeamContinuityQueries.GetMaximumNormalAngle(guide, new(0, 1), face, face);
        await SeamReportReference.CheckAngle(name, angle);
    }

    private static BrepFace Ridge(double a, double b, double c) => new(new BSplineSurface(1, 1,
        [default, new(0, a, 0), new(0, b, 0), new(0, c, 0), new(0, 1, 0),
         new(1, 0, 0), new(1, a, 0), new(1, b, .12), new(1, c, 0), new(1, 1, 0)],
        [0, 0, 1, 1], [0, 0, a, b, c, 1, 1]), []);
}
