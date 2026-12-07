namespace TedToolkit.Geometry.Tests;

internal sealed class PlanarProfileSelfContactTests
{
    [Test]
    public async Task Should_distinguish_a_crossing_from_the_intended_joins_of_a_polygon()
    {
        var rectangle = Polygon(new(0, 0), new(4, 0), new(4, 4), new(0, 4));
        var crossed = Polygon(new(0, 0), new(4, 4), new(4, 0), new(0, 4));

        await Assert.That(rectangle.HasSelfIntersections(1e-7) is false).IsTrue();
        await Assert.That(crossed.HasSelfIntersections(1e-7) is true).IsTrue();
        await Assert.That(crossed.Reverse().HasSelfIntersections(1e-7) is true).IsTrue();
    }

    [Test]
    [Arguments(.001, true)]
    [Arguments(.0001, false)]
    public async Task Should_detect_a_near_contact_away_from_the_polygon_joins(double tolerance, bool touching)
    {
        var loop = Polygon(new(0, 0), new(10, 0), new(10, 10), new(6, 10), new(6, .0005), new(4, .0005),
            new(4, 10), new(0, 10));

        await Assert.That(loop.HasSelfIntersections(tolerance)).IsEqualTo(touching);
    }

    [Test]
    public async Task Should_find_a_second_line_and_arc_intersection_from_their_shared_join()
    {
        const double radius = 1e6;
        const double tolerance = 1e-9;
        var arc = new ProfileArc(new(0, radius), radius, -Math.PI / 2, 1e-6);
        Point2d start = new(.4, 4e-8);
        Point2d far = new(arc.End.X, -1);
        Point2d near = new(.4, -1);
        var loop = new PlanarProfileLoop([new ProfileLine(start, default), arc, new ProfileLine(arc.End, far),
            new ProfileLine(far, near), new ProfileLine(near, start)]);

        await Assert.That(loop.IsClosed(tolerance)).IsTrue();
        await Assert.That(loop.HasSelfIntersections(tolerance) is true).IsTrue();
        await Assert.That(loop.HasSelfIntersections(tolerance, [1, 1, 0, 0, 0]) is false).IsTrue();
    }

    [Test]
    public async Task Should_find_the_reflected_join_of_two_nearly_tangent_circular_arcs()
    {
        const double separation = 1e6;
        const double angle = 1e-7;
        const double tolerance = 1e-9;
        var radius = separation / Math.Cos(angle);
        var left = new ProfileArc(new(-separation, 0), radius, -5 * angle, 6 * angle);
        var right = new ProfileArc(new(separation, 0), radius, Math.PI - angle, 6 * angle);
        var loop = new PlanarProfileLoop([left, right, new ProfileLine(right.End, left.Start)]);

        await Assert.That(loop.IsClosed(tolerance)).IsTrue();
        await Assert.That(loop.HasSelfIntersections(tolerance) is true).IsTrue();
        await Assert.That(loop.HasSelfIntersections(tolerance, [1, 1, 0]) is false).IsTrue();
    }

    private static PlanarProfileLoop Polygon(params Point2d[] points) => new([.. points.Select((point, i) =>
        new ProfileLine(point, points[(i + 1) % points.Length]))]);
}
