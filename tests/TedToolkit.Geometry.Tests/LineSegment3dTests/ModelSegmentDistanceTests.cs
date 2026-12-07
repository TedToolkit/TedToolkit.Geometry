namespace TedToolkit.Geometry.Tests.LineSegment3dTests;

internal sealed class ModelSegmentDistanceTests
{
    [Test]
    [Arguments("inside", 2, true)]
    [Arguments("before", -2, false)]
    [Arguments("after", 8, false)]
    [Arguments("on-end", 5, true)]
    public async Task Should_match_clamped_distance_and_perpendicular_foot(string key, double x, bool hasFoot)
    {
        var segment = new LineSegment3d(new(1, 2, 3), new(5, 2, 3));
        var point = new Point3d(x, 5, 7);
        var expected = (await LoftCircleMatchingTests.ReadNative())[$"nurbs-segment-distance-{key}"];
        await Assert.That(segment.GetDistanceTo(point)).IsEqualTo(expected[0]).Within(2e-14);
        await Assert.That(segment.TryGetPerpendicularDistanceTo(point, out var perpendicular)).IsEqualTo(hasFoot);
        await Assert.That(hasFoot).IsEqualTo(expected[1] == 1);
        await Assert.That(perpendicular).IsEqualTo(expected[2]).Within(2e-14);
    }

    [Test]
    [Arguments("short", 1d, 1.1, true)]
    [Arguments("equal-threshold", 1d, 1d, false)]
    [Arguments("point", 0d, 1e-7, true)]
    public async Task Should_use_the_midpoint_only_strictly_below_the_collapse_threshold(string key, double end, double tolerance,
        bool hasFoot)
    {
        var segment = new LineSegment3d(default, new(end, 0, 0));
        var point = new Point3d(3, 1, 0);
        var expected = (await LoftCircleMatchingTests.ReadNative())[$"nurbs-segment-distance-{key}"];
        await Assert.That(segment.GetDistanceTo(point, tolerance)).IsEqualTo(expected[0]).Within(2e-14);
        await Assert.That(segment.TryGetPerpendicularDistanceTo(point, out var perpendicular, tolerance)).IsEqualTo(hasFoot);
        await Assert.That(hasFoot).IsEqualTo(expected[1] == 1);
        await Assert.That(perpendicular).IsEqualTo(expected[2]).Within(2e-14);
    }

    [Test]
    public async Task Should_handle_chords_longer_than_double_range_and_reject_invalid_settings()
    {
        var segment = new LineSegment3d(new(-1e308, 0, 0), new(1e308, 0, 0));
        var point = new Point3d(0, 3, 4);
        await Assert.That(segment.GetDistanceTo(point)).IsEqualTo(5d).Within(2e-14);
        await Assert.That(segment.TryGetPerpendicularDistanceTo(point, out var perpendicular)).IsTrue();
        await Assert.That(perpendicular).IsEqualTo(5d).Within(2e-14);
        var remote = new LineSegment3d(new(1e308, 0, 0), new(1.5e308, 0, 0));
        var outside = new Point3d(-1e308, 1, 0);
        await Assert.That(remote.TryGetPerpendicularDistanceTo(outside, out _)).IsFalse();
        await Assert.That(() => remote.GetDistanceTo(outside)).Throws<ArithmeticException>();
        var native = (await LoftCircleMatchingTests.ReadNative())["nurbs-segment-distance-zero-threshold"];
        await Assert.That(native.All(value => value == 1)).IsTrue();
        await Assert.That(() => default(LineSegment3d).GetDistanceTo(point, 0)).Throws<ArithmeticException>();
        await Assert.That(() => default(LineSegment3d).TryGetPerpendicularDistanceTo(point, out _, 0)).Throws<ArithmeticException>();
        await Assert.That(() => segment.GetDistanceTo(point, -1)).Throws<ArgumentOutOfRangeException>();
    }
}
