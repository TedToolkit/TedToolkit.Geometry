namespace TedToolkit.Geometry.Tests;

internal sealed class UvLoopAreaTests
{
    /// <summary>Replays SolidCore's signed-area regressions for orientation, translation, rational cancellation, and zero area.</summary>
    [Test]
    [Arguments("translated-square", false)]
    [Arguments("translated-square", true)]
    [Arguments("thin-quarter-annulus", false)]
    [Arguments("thin-quarter-annulus", true)]
    [Arguments("retraced-arc", false)]
    [Arguments("retraced-arc", true)]
    public async Task Should_enclose_the_area_and_match_the_solidcore_sign(string fixture, bool reverse)
    {
        var (segments, exactArea) = ReadLoop(fixture);
        if (reverse)
        {
            segments = segments.Reverse().Select(segment => (segment.Curve, !segment.Reversed)).ToArray();
            exactArea = -exactArea;
        }
        var native = (await CurvatureSampleReference.Read())[$"uv-loop-area-{fixture}-{(reverse ? "reverse" : "forward")}"];

        var succeeded = UvLoopArea.TryEnclose(segments, out var area);

        await Assert.That(succeeded).IsTrue();
        await Assert.That(area.Low).IsLessThanOrEqualTo(exactArea);
        await Assert.That(area.High).IsGreaterThanOrEqualTo(exactArea);
        await Assert.That(area.Low <= native[2] && native[1] <= area.High).IsTrue();
        var sign = area.Low > 0 ? 1 : area.High < 0 ? -1 : 0;
        await Assert.That(sign).IsEqualTo((int)native[0]);
    }

    private static ((BSplineCurve Curve, bool Reversed)[] Segments, double Area) ReadLoop(string fixture)
    {
        const double radius = 1e4;
        const double beyond = radius + .001;
        var outer = Quarter(beyond);
        if (fixture == "retraced-arc")
            return ([(outer, false), (outer, true)], 0);
        if (fixture == "thin-quarter-annulus")
            return ([(Line(new(radius, 0, 0), new(beyond, 0, 0)), false), (outer, false),
                (Line(new(0, beyond, 0), new(0, radius, 0)), false), (Quarter(radius), true)],
                Math.PI / 4 * (beyond - radius) * (beyond + radius));
        const double origin = 1e6;
        Point3d[] points = [new(origin, origin, 0), new(origin + 4, origin, 0),
            new(origin + 4, origin + 4, 0), new(origin, origin + 4, 0)];
        return (Enumerable.Range(0, 4).Select(i => (Line(points[i], points[(i + 1) % 4]), false)).ToArray(), 16);
    }

    private static BSplineCurve Line(Point3d start, Point3d end) => new(1, [start, end], [0, 0, 1, 1]);

    private static BSplineCurve Quarter(double radius) => new(2, [new(radius, 0, 0), new(radius, radius, 0), new(0, radius, 0)],
        [0, 0, 0, 1, 1, 1], [1, Math.Sqrt(.5), 1]);
}
