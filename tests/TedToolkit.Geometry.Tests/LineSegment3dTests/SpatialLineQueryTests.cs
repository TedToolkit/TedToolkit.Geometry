namespace TedToolkit.Geometry.Tests.LineSegment3dTests;

internal sealed class SpatialLineQueryTests
{
    private static readonly Plane3d AxialPlane = new(new(0, 0, 2), new(0, 0, 5));

    [Test]
    [Arguments("plane-inside", 2d, -1d, 4d, true)]
    [Arguments("plane-outside", 0d, 0d, 1d, true)]
    [Arguments("plane-unbounded", 0d, 0d, 1d, false)]
    [Arguments("plane-endpoint", 3d, -4d, 2d, true)]
    [Arguments("parallel", 1d, 0d, 0d, false)]
    [Arguments("near-parallel", 1d, 0d, 5e-10, false)]
    public async Task Should_match_line_plane_hits_outside_parameters_and_parallelism(string key,
        double x, double y, double z, bool bounded)
    {
        var actual = bounded ? new LineSegment3d(default, new(x, y, z)).Intersect(AxialPlane)
            : new Line3d(default, new(x, y, z)).Intersect(AxialPlane);
        var expected = (await LoftCircleMatchingTests.ReadNative())[$"spatial-line-{key}"];
        await Assert.That((int)actual.Kind).IsEqualTo((int)expected[0]);
        await Assert.That(actual.Parameter.HasValue).IsEqualTo(expected.Length >= 2);
        await Assert.That(actual.Point.HasValue).IsEqualTo(expected.Length == 5);
        if (actual.Parameter is { } parameter)
            await Assert.That(parameter).IsEqualTo(expected[1]).Within(2e-14);
        if (actual.Point is { } point)
            await Assert.That(point.OffsetFrom(AdvancedSplineGeometryParityTests.ReadPoint(expected, 2)).Length)
                .IsLessThan(2e-14);
    }

    [Test]
    [Arguments("project-inside", 2d, true)]
    [Arguments("project-outside", 6d, true)]
    [Arguments("project-unbounded", 6d, false)]
    public async Task Should_match_perpendicular_line_projection_and_keep_the_unclipped_parameter(string key, double x, bool bounded)
    {
        var origin = new Point3d(1, 1, 2);
        var point = new Point3d(x, 4, 5);
        var actual = bounded ? new LineSegment3d(origin, new(5, 1, 2)).ProjectPoint(point)
            : new Line3d(origin, new(4, 0, 0)).ProjectPoint(point);
        var expected = (await LoftCircleMatchingTests.ReadNative())[$"spatial-line-{key}"];
        await Assert.That(actual.Parameter).IsEqualTo(expected[1]).Within(2e-14);
        await Assert.That(actual.Point.HasValue).IsEqualTo(expected[0] == 2);
        if (actual.Point is { } projected)
            await Assert.That(projected.OffsetFrom(AdvancedSplineGeometryParityTests.ReadPoint(expected, 2)).Length)
                .IsLessThan(2e-14);
    }

    [Test]
    [Arguments("skew", 2d, -3d, 5d)]
    [Arguments("cross", 4d, -3d, 0d)]
    [Arguments("outside", 6d, -3d, 0d)]
    [Arguments("pair-parallel", 0d, 1d, 0d)]
    public async Task Should_match_the_closest_approach_midpoint_and_interval_filters(string key, double x, double y, double z)
    {
        var first = new LineSegment3d(default, new(4, 0, 0));
        var second = new LineSegment3d(new(x, y, z), key == "pair-parallel" ? new(1, 1 + 1e-7, 0) : new(x, 3, z));
        var actual = first.FindClosestApproach(second);
        var expected = (await LoftCircleMatchingTests.ReadNative())[$"spatial-line-{key}"];
        await Assert.That(actual.HasValue).IsEqualTo(expected[0] == 1);
        if (actual is not { } approach)
            return;
        await Assert.That(approach.FirstParameter).IsEqualTo(expected[1]).Within(2e-14);
        await Assert.That(approach.SecondParameter).IsEqualTo(expected[2]).Within(2e-14);
        await Assert.That(approach.Midpoint.OffsetFrom(AdvancedSplineGeometryParityTests.ReadPoint(expected, 3)).Length)
            .IsLessThan(2e-14);
        await Assert.That(approach.FirstPoint).IsEqualTo(first.Evaluate(approach.FirstParameter));
        await Assert.That(approach.SecondPoint).IsEqualTo(second.Evaluate(approach.SecondParameter));
        var gap = approach.SecondPoint.OffsetFrom(approach.FirstPoint);
        await Assert.That(gap.Dot(first.End.OffsetFrom(first.Start))).IsEqualTo(0d).Within(1e-14);
        await Assert.That(gap.Dot(second.End.OffsetFrom(second.Start))).IsEqualTo(0d).Within(1e-14);
    }

    [Test]
    public async Task Should_match_orthogonal_plane_projection_and_implicit_coordinates()
    {
        var plane = new Plane3d(new(1, 2, 3), new(0, 3, 4));
        var point = new Point3d(4, -3, 9);
        var expected = (await LoftCircleMatchingTests.ReadNative())["spatial-line-plane-projection"];
        var projected = plane.ProjectPoint(point);
        var (normal, offset) = plane.GetImplicitCoefficients();
        await Assert.That(projected.OffsetFrom(AdvancedSplineGeometryParityTests.ReadPoint(expected, 0)).Length).IsLessThan(2e-14);
        await Assert.That(normal.Subtract(AdvancedSplineGeometryParityTests.ReadVector(expected, 3)).Length).IsLessThan(2e-14);
        await Assert.That(offset).IsEqualTo(expected[6]).Within(2e-14);
        await Assert.That(plane.GetSignedDistanceTo(point)).IsEqualTo(expected[7]).Within(2e-14);
        await Assert.That(plane.GetSignedDistanceTo(projected)).IsEqualTo(0d).Within(2e-14);
    }

    [Test]
    public async Task Should_use_scaled_geometry_and_filter_a_nonunit_parameter_interval()
    {
        var segment = new LineSegment3d(new(-1e308, 0, 0), new(1e308, 0, 0));
        var plane = new Plane3d(default, new(1, 0, 0));
        var intersection = segment.Intersect(plane);
        await Assert.That(intersection.Kind).IsEqualTo(LinePlaneIntersectionKind.Hit);
        await Assert.That(intersection.Parameter).IsEqualTo(.5d);
        await Assert.That(intersection.Point).IsEqualTo(default(Point3d));
        var perpendicular = new LineSegment3d(new(0, -1e308, 4), new(0, 1e308, 4));
        var approach = segment.FindClosestApproach(perpendicular).GetValueOrDefault();
        await Assert.That(approach.Midpoint).IsEqualTo(new Point3d(0, 0, 2));
        await Assert.That(approach.FirstParameter).IsEqualTo(.5);
        await Assert.That(approach.SecondParameter).IsEqualTo(.5);
        var line = new Line3d(new(1, 1, 2), new(4, 0, 0));
        var foot = line.ProjectPoint(new(9, 4, 5), new(1, 3));
        await Assert.That(foot.Parameter).IsEqualTo(2d);
        await Assert.That(foot.Point).IsEqualTo(new Point3d(9, 1, 2));
        var boundedMiss = line.ProjectPoint(new(0, 4, 5), new(1, 3));
        await Assert.That(boundedMiss.Parameter).IsEqualTo(-.25);
        await Assert.That(boundedMiss.Point.HasValue).IsFalse();
    }

    [Test]
    public async Task Should_refuse_invalid_planes_directions_and_intervals()
    {
        var expected = (await LoftCircleMatchingTests.ReadNative())["spatial-line-refusals"];
        await Assert.That(expected.All(flag => flag == 1)).IsTrue();
        var line = new Line3d(default, new(1, 0, 0));
        await Assert.That(() => default(Line3d).Intersect(AxialPlane)).Throws<ArgumentException>();
        await Assert.That(() => line.FindClosestApproach(default)).Throws<ArgumentException>();
        await Assert.That(() => default(Line3d).ProjectPoint(default)).Throws<ArgumentException>();
        await Assert.That(() => default(Plane3d).ProjectPoint(default)).Throws<ArgumentException>();
        await Assert.That(() => line.Intersect(AxialPlane, ParameterInterval.Empty)).Throws<ArgumentOutOfRangeException>();
    }
}
