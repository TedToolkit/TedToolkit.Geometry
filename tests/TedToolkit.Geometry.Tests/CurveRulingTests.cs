namespace TedToolkit.Geometry.Tests;

internal sealed class CurveRulingTests
{
    [Test]
    [Arguments("cross", .2, 1.4, 1d)]
    [Arguments("start", 0d, 1d, 0d)]
    [Arguments("end", -.5, 0d, 0d)]
    [Arguments("near", .2, .9, 1d)]
    [Arguments("opposite", 3.5, 4.5, 1d)]
    [Arguments("wrapped", 5.9, 6.5, .1)]
    public async Task Should_match_circle_crossings_endpoints_and_the_angular_wrap(string key, double start, double end, double angle)
    {
        var circle = new Circle3d(FrameAt(new(1, 1, 3)), 2);
        ICurve3d arc = new CircularArc3d(circle, start, end);
        var result = arc.FindRulingCrossing(new(start, end), FrameAt(new(1, 1, 0)), angle);
        await CheckNative(key, result);
        if (key == "start")
            await Assert.That(result.GetValueOrDefault().Parameter).IsEqualTo(start);
        if (key == "end")
            await Assert.That(result.GetValueOrDefault().Parameter).IsEqualTo(end);
    }

    [Test]
    public async Task Should_match_decreasing_angles_and_a_rational_curve_parameter()
    {
        ICurve3d segment = new LineSegment3d(new(2, 1, 0), new(2, -1, 0));
        await CheckNative("reverse", segment.FindRulingCrossing(new(0, 1), default, 0));
        var quarter = AdvancedSplineGeometryParityTests.Quarter().Reparameterize(new(-2, 3));
        var result = quarter.FindRulingCrossing(new(-2, 3), default, .6);
        await CheckNative("rational", result);
        var hit = result.GetValueOrDefault();
        await Assert.That(Math.Atan2(hit.Point.Y, hit.Point.X)).IsEqualTo(.6).Within(2e-14);
        await Assert.That(Math.Abs(hit.Parameter - .6)).IsGreaterThan(.1);
    }

    [Test]
    public async Task Should_keep_the_one_sided_endpoint_inside_the_curve_piece()
    {
        var curve = BSplineCurve.FromControlNet(1, [new(1, 1, 0), new(1, 2, 0), new(1, -1, 0), new(1, 1, 0)],
            [0, 0, 1, 1, 2, 2]);
        var result = curve.FindRulingCrossing(new(0, 1), default, 0);
        await Assert.That(result.HasValue).IsTrue();
        await Assert.That(result.GetValueOrDefault().ReachesAngle).IsFalse();
        await Assert.That(result.GetValueOrDefault().Parameter).IsEqualTo(0d);
        var other = curve.FindRulingCrossing(new(1, 2), default, 0);
        await Assert.That(other.GetValueOrDefault().ReachesAngle).IsTrue();
        await Assert.That(other.GetValueOrDefault().Parameter).IsEqualTo(1.5d);
    }

    [Test]
    public async Task Should_report_an_unavailable_evaluation_at_a_rational_pole()
    {
        var curve = new HomogeneousBSplineCurve(1, [new(new(1, -1, 0), 1), new(new(-1, -1, 0), -1)],
            [0, 0, 1, 1]);
        await CheckNative("pole", curve.FindRulingCrossing(new(0, 1), default, 0));
        await Assert.That(() => curve.FindRulingCrossing(new(-1, 1), default, 0)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => curve.FindRulingCrossing(new(0, 1), default, double.NaN)).Throws<ArgumentOutOfRangeException>();
    }

    private static Frame3d FrameAt(Point3d point)
    {
        if (!Frame3d.TryCreate(point, new(1, 0, 0), new(0, 1, 0), out var frame))
            throw new InvalidOperationException("The test frame is invalid.");
        return frame;
    }

    private static async Task CheckNative(string key, CurveRulingCrossing? result)
    {
        var reference = (await LoftCircleMatchingTests.ReadNative())[$"curve-ruling-{key}"];
        await Assert.That(result.HasValue).IsEqualTo(reference[0] >= 0);
        if (result is not { } actual)
            return;
        await Assert.That(actual.ReachesAngle).IsEqualTo(reference[0] == 1);
        await Assert.That(actual.Parameter).IsEqualTo(reference[1]).Within(2e-13);
        await Assert.That(actual.Point.OffsetFrom(AdvancedSplineGeometryParityTests.ReadPoint(reference, 2)).Length)
            .IsLessThan(2e-13);
    }
}
