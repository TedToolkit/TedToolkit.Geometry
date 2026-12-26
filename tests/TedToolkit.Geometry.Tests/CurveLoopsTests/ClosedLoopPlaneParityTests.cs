namespace TedToolkit.Geometry.Tests.CurveLoopsTests;

internal sealed class ClosedLoopPlaneParityTests
{
    private const double Tolerance = 1e-5;

    [Test]
    [Arguments(0d)]
    [Arguments(.01)]
    [Arguments(21d)]
    [Arguments(1e4)]
    [Arguments(1e6)]
    public async Task Should_keep_the_plane_normal_of_a_closed_sliver_with_a_short_endpoint_gap(double z)
    {
        // Native issue_32151_single_loop_off_origin_sliver_keeps_plane_normal.
        ICurve3d[] curves = [new LineSegment3d(new(0, 0, z), new(7, 0, z)),
            new LineSegment3d(new(7, 0, z), new(7, 1e-4, z)),
            new LineSegment3d(new(7, 1e-4, z), new(0, 5e-6, z))];
        await Assert.That(CurveLoops.TryOrderBounded(curves, out var ordered, Tolerance)).IsTrue();
        await Assert.That(ordered!.CurveCounts.ToArray().SequenceEqual([3])).IsTrue();
        var normal = ordered.Plane.Normal;
        await Assert.That(normal.X).IsEqualTo(0d);
        await Assert.That(normal.Y).IsEqualTo(0d);
        await Assert.That(Math.Abs(normal.Z)).IsEqualTo(1d);
    }

    [Test]
    public async Task Should_keep_the_chord_plane_when_newells_world_coordinate_sum_cancels()
    {
        // Native issue_32151_single_loop_sliver_where_newell_cancels_keeps_plane_normal.
        ICurve3d[] curves = [new LineSegment3d(new(0, -73.5, 0), new(0, -66.5, 0)),
            new LineSegment3d(new(0, -66.5, 0), new(-1e-4, -66.5, 0)),
            new LineSegment3d(new(-1e-4, -66.5, 0), new(-5e-6, -73.5, 0))];
        await Assert.That(CurveLoops.TryOrderBounded(curves, out var ordered, Tolerance)).IsTrue();
        await Assert.That(ordered!.CurveCounts.ToArray().SequenceEqual([3])).IsTrue();
        var normal = ordered.Plane.Normal;
        await Assert.That(normal.X).IsEqualTo(0d);
        await Assert.That(normal.Y).IsEqualTo(0d);
        await Assert.That(Math.Abs(normal.Z)).IsEqualTo(1d);
    }

    [Test]
    public async Task Should_use_a_point_on_the_loop_as_the_area_origin_even_for_an_oblique_plane()
    {
        // All coordinates, the width and the endpoint gap are dyadic, so the four points
        // lie exactly in x-y+z=constant. Their coordinatewise bounds midpoint lies off it.
        const double width = 1d / 8192;
        const double gap = 1d / 262144;
        Point3d At(double u, double v) => new(20 + u - v, -7 + u, 1024 + v);
        ICurve3d[] curves = [new LineSegment3d(At(0, 0), At(7, 0)),
            new LineSegment3d(At(7, 0), At(7, width)),
            new LineSegment3d(At(7, width), At(0, gap))];
        await Assert.That(CurveLoops.TryOrderBounded(curves, out var ordered, Tolerance)).IsTrue();
        var normal = ordered!.Plane.Normal;
        var expected = new Vector3d(1, -1, 1).Divide(Math.Sqrt(3));
        await Assert.That(normal.Subtract(expected).Length).IsLessThan(1e-12);
    }

    [Test]
    [Arguments(20d)]
    [Arguments(1e10)]
    public async Task Should_weight_multiple_loop_directions_by_their_chord_areas(double secondX)
    {
        // Native issue_3659_loops_count_by_their_area: a 10x10 square on z=0 and a
        // 20x20 square tilted a little about X. Their doubled area ratio is one to four.
        const double angle = 1e-4;
        var (sin, cos) = Math.SinCos(angle);
        var a = Polygon([default, new(10, 0, 0), new(10, 10, 0), new(0, 10, 0)]);
        var b = Polygon([Tilt(secondX, -10), Tilt(secondX + 20, -10), Tilt(secondX + 20, 10), Tilt(secondX, 10)]);
        await Assert.That(CurveLoops.TryOrderBounded([.. a, .. b], out var ordered, Tolerance)).IsTrue();
        await Assert.That(ordered!.CurveCounts.ToArray().SequenceEqual([4, 4])).IsTrue();
        var expected = new Vector3d(0, -4 * sin, 1 + 4 * cos);
        expected = expected.Divide(expected.Length);
        await Assert.That(ordered.Plane.Normal.Subtract(expected).Length).IsLessThan(1e-12);

        // The first loop's orientation determines the result even when the second is reversed.
        var reversed = b.Reverse().Select(curve => (ICurve3d)new LineSegment3d(
            ((LineSegment3d)curve).End, ((LineSegment3d)curve).Start)).ToArray();
        await Assert.That(CurveLoops.TryOrderBounded([.. a, .. reversed], out ordered, Tolerance)).IsTrue();
        await Assert.That(ordered!.Plane.Normal.Subtract(expected).Length).IsLessThan(1e-12);

        Point3d Tilt(double x, double y) => new(x, y * cos, y * sin);
    }

    [Test]
    public async Task Should_keep_the_area_sum_direction_when_its_unscaled_squared_length_overflows()
    {
        // Native issue_3659_an_area_sum_past_the_square_root_of_max_keeps_its_direction.
        const double side = 7e76;
        var a = Square(0);
        var b = Square(2 * side);
        await Assert.That(CurveLoops.TryOrderBounded([.. a, .. b], out var ordered, Tolerance)).IsTrue();
        await Assert.That(ordered!.CurveCounts.ToArray().SequenceEqual([4, 4])).IsTrue();
        await Assert.That(ordered.Plane.Normal).IsEqualTo(new Vector3d(0, 0, 1));

        static ICurve3d[] Square(double x) => Polygon([new(x, 0, 0), new(x + side, 0, 0),
            new(x + side, side, 0), new(x, side, 0)]);
    }

    [Test]
    public async Task Should_preserve_refusal_of_collinear_and_open_chains()
    {
        // Native retains a legacy non-planar status for off-origin collinear loops,
        // and refuses loops with neither normal. The managed ordering contract requires
        // actual closed planar loops, so both statuses appear as false.
        ICurve3d[] collinear = [new LineSegment3d(new(10, 0, 0), new(10, 10, 10)),
            new LineSegment3d(new(10, 10, 10), new(10, 5e-6, 5e-6))];
        await Assert.That(CurveLoops.TryOrderBounded(collinear, out _, Tolerance)).IsFalse();
        ICurve3d[] zero = [new LineSegment3d(default, new(10, 0, 0)), new LineSegment3d(new(10, 0, 0), default)];
        await Assert.That(CurveLoops.TryOrderBounded(zero, out _, Tolerance)).IsFalse();
        ICurve3d[] open = [new LineSegment3d(default, new(10, 0, 0)), new LineSegment3d(new(10, 0, 0), new(10, 10, 0))];
        await Assert.That(CurveLoops.TryOrderBounded(open, out _, Tolerance)).IsFalse();
    }

    private static ICurve3d[] Polygon(Point3d[] points) => Enumerable.Range(0, points.Length)
        .Select(i => (ICurve3d)new LineSegment3d(points[i], points[(i + 1) % points.Length])).ToArray();
}
