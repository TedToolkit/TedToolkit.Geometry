using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed class PortableCurveClosestPointTests
{
    private const double Tolerance = 1e-6;

    /// <summary>Finds the perpendicular foot inside the whole line record and clips an exterior foot to its end.</summary>
    [Test]
    [Arguments(4d, .4)]
    [Arguments(15d, 1d)]
    public async Task Should_find_the_nearest_point_on_the_whole_line(double targetX, double parameter)
    {
        var line = new SegmentRecord(default, new(10, 0, 0));
        var expected = new Coordinate3(10 * parameter, 0, 0);
        var target = new Coordinate3(targetX, 3, 0);
        await AssertHit(CurveOperations.FindClosestPoint(line, target, Tolerance), parameter, expected, Distance(expected, target));
    }

    /// <summary>Preserves the record's line parameter scale within a clipped or extended interval.</summary>
    [Test]
    [Arguments(.5, 1d, 4d, .5)]
    [Arguments(1.2, 2d, 15d, 1.5)]
    public async Task Should_search_the_requested_line_interval(double first, double last, double targetX, double parameter)
    {
        var line = new SegmentRecord(default, new(10, 0, 0));
        var target = new Coordinate3(targetX, 3, 0);
        var expected = new Coordinate3(10 * parameter, 0, 0);
        var nearest = CurveOperations.FindClosestPointOver(line, new(first, last), target, Tolerance);
        await AssertHit(nearest, parameter, expected, Distance(expected, target));
    }

    /// <summary>Keeps interior perpendicular feet within the tolerance of either interval end.</summary>
    [Test]
    [Arguments(.0005)]
    [Arguments(9.9995)]
    public async Task Should_keep_the_interior_foot_near_an_endpoint(double x)
    {
        var line = new SegmentRecord(default, new(10, 0, 0));
        var target = new Coordinate3(x, .001, 0);
        var nearest = CurveOperations.FindClosestPointOver(line, new(0, 1), target, .01);
        await AssertHit(nearest, x / 10, new(x, 0, 0), .001);
    }

    /// <summary>Finds a circle's nearest point or interval endpoint and returns radians in the requested turn.</summary>
    [Test]
    [Arguments(0d)]
    [Arguments(Math.Tau)]
    public async Task Should_preserve_the_requested_circle_turn(double start)
    {
        var circle = new CircleRecord(default, new(1, 0, 0), new(0, 1, 0), 10);
        var quarter = new TrimIntervalRecord(start, start + Math.PI / 2);
        var interior = CurveOperations.FindClosestPointOver(circle, quarter, new(12, 16, 0), Tolerance);
        await AssertHit(interior, start + Math.Atan2(8, 6), new(6, 8, 0), 10);

        var target = new Coordinate3(0, -20, 3);
        var clipped = CurveOperations.FindClosestPointOver(circle, quarter, target, Tolerance);
        await AssertHit(clipped, start, new(10, 0, 0), Math.Sqrt(509));
        var whole = CurveOperations.FindClosestPoint(circle, target, Tolerance);
        await AssertHit(whole, 3 * Math.PI / 2, new(0, -10, 0), Math.Sqrt(109));
    }

    /// <summary>Solves a distant conic turn in a small angular chart and retains its geometric witness.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_keep_the_exact_nearest_point_in_a_distant_circle_turn(bool positiveTurn)
    {
        var circle = new CircleRecord(default, new(1, 0, 0), new(0, 1, 0), 10);
        var interval = positiveTurn ? new TrimIntervalRecord(999_999_999_999, 1e12) : new(-1e12, -999_999_999_999);
        var sign = positiveTurn ? 1 : -1;
        var expectedParameter = sign * (159_154_943_092d * Math.Tau - Math.PI / 2);
        var nearest = CurveOperations.FindClosestPointOver(circle, interval, new(0, -20 * sign, 3), Tolerance);

        await AssertHit(nearest, expectedParameter, new(0, -10 * sign, 0), Math.Sqrt(109));
    }

    /// <summary>Uses the exact quarter angle when the authored conic bound falls within the construction rounding tolerance.</summary>
    [Test]
    public async Task Should_snap_a_conic_interval_bound_to_its_quarter_turn()
    {
        var circle = new CircleRecord(default, new(1, 0, 0), new(0, 1, 0), 10);
        var interval = new TrimIntervalRecord(1e-11, Math.PI / 2);
        var nearest = CurveOperations.FindClosestPointOver(circle, interval, new(0, -20, 3), Tolerance);

        await Assert.That(nearest.HasValue).IsTrue();
        var hit = nearest!.Value;
        await Assert.That(hit.Parameter).IsEqualTo(0d);
        await Assert.That(hit.Point).IsEqualTo(new Coordinate3(10, 0, 0));
        await Assert.That(hit.Distance).IsEqualTo(Math.Sqrt(509)).Within(1e-9);
    }

    /// <summary>Uses the active inner knots of an unclamped spline and refuses windows outside them.</summary>
    [Test]
    public async Task Should_use_the_active_spline_interval()
    {
        var spline = new SplineCurveRecord(1, [default, new(10, 0, 0)], [1, 2, 5, 6], []);
        var target = new Coordinate3(4, 3, 0);
        var whole = CurveOperations.FindClosestPoint(spline, target, Tolerance);
        await AssertHit(whole, 3.2, new(4, 0, 0), 3);
        var clipped = CurveOperations.FindClosestPointOver(spline, new(3.5, 4.5), target, Tolerance);
        await AssertHit(clipped, 3.5, new(5, 0, 0), Math.Sqrt(10));

        Action outside = () => CurveOperations.FindClosestPointOver(spline, new(1.5, 4), target, Tolerance);
        await Assert.That(outside).Throws<ArgumentOutOfRangeException>();
    }

    /// <summary>Replays the native wavy control net and compares the reported closest distance with dense samples.</summary>
    [Test]
    [Arguments(25d, 15d, 3d)]
    [Arguments(-5d, 5d, 0d)]
    [Arguments(12d, -30d, 10d)]
    [Arguments(55d, 2d, -1d)]
    public async Task Should_find_a_point_on_the_wavy_spline_that_is_no_farther_than_samples(double x, double y, double z)
    {
        var curve = new SplineCurveRecord(3,
            [default, new(10, 20, 0), new(20, -20, 5), new(30, 20, -5), new(40, -10, 0), new(50, 0, 0)],
            [0, 0, 0, 0, 1d / 3, 2d / 3, 1, 1, 1, 1], []);
        var target = new Coordinate3(x, y, z);
        var nearest = CurveOperations.FindClosestPoint(curve, target, Tolerance);
        await Assert.That(nearest.HasValue).IsTrue();
        var hit = nearest!.Value;
        var geometry = CurveConverter.ToKernel(curve);
        var point = geometry.Evaluate(hit.Parameter);
        await Assert.That(Distance(hit.Point, new(point.X, point.Y, point.Z))).IsLessThan(1e-8);
        await Assert.That(hit.Distance).IsEqualTo(Distance(hit.Point, target)).Within(1e-9);

        var expectedBound = double.PositiveInfinity;
        for (var i = 0; i <= 400; i++)
        {
            var sample = geometry.Evaluate(i / 400d);
            expectedBound = Math.Min(expectedBound, Distance(target, new(sample.X, sample.Y, sample.Z)));
        }
        await Assert.That(hit.Distance).IsLessThanOrEqualTo(expectedBound + 1e-9);
    }

    /// <summary>Rejects zero-width, backwards, nonfinite, and excessive interval endpoints.</summary>
    [Test]
    [Arguments(1d, 1d)]
    [Arguments(1d, 0d)]
    [Arguments(double.NaN, 1d)]
    [Arguments(0d, double.PositiveInfinity)]
    [Arguments(0d, 1e12 + 1)]
    public async Task Should_refuse_invalid_line_intervals(double start, double end)
    {
        var line = new SegmentRecord(default, new(10, 0, 0));
        Action find = () => CurveOperations.FindClosestPointOver(line, new(start, end), new(1, 1, 0), Tolerance);
        await Assert.That(find).Throws<ArgumentOutOfRangeException>();
    }

    /// <summary>Rejects a conic interval wider than one turn.</summary>
    [Test]
    public async Task Should_refuse_an_interval_wider_than_one_turn()
    {
        var circle = new CircleRecord(default, new(1, 0, 0), new(0, 1, 0), 10);
        Action find = () => CurveOperations.FindClosestPointOver(circle, new(0, 7), new(1, 1, 0), Tolerance);
        await Assert.That(find).Throws<ArgumentOutOfRangeException>();
    }

    /// <summary>Rejects a nonfinite or oversized target before solving the free curve.</summary>
    [Test]
    [Arguments(double.NaN)]
    [Arguments(double.PositiveInfinity)]
    [Arguments(double.NegativeInfinity)]
    [Arguments(1e9 + 1)]
    public async Task Should_refuse_invalid_targets(double x)
    {
        var line = new SegmentRecord(default, new(10, 0, 0));
        Action find = () => CurveOperations.FindClosestPoint(line, new(x, 0, 0), Tolerance);
        await Assert.That(find).Throws<ArgumentException>();
    }

    /// <summary>Rejects nonfinite and nonpositive model-space tolerances.</summary>
    [Test]
    [Arguments(double.NaN)]
    [Arguments(double.PositiveInfinity)]
    [Arguments(0d)]
    [Arguments(-1d)]
    public async Task Should_refuse_invalid_tolerances(double tolerance)
    {
        var line = new SegmentRecord(default, new(10, 0, 0));
        Action find = () => CurveOperations.FindClosestPoint(line, new(1, 1, 0), tolerance);
        await Assert.That(find).Throws<ArgumentOutOfRangeException>();
    }

    /// <summary>Rejects a collapsed line, an unusable circle, and a rational weight below the record limit.</summary>
    [Test]
    public async Task Should_refuse_invalid_curve_records()
    {
        var line = new SegmentRecord(default, default);
        var circle = new CircleRecord(default, new(1, 0, 0), new(0, 1, 0), 1e-12);
        var spline = new SplineCurveRecord(1, [default, new(1, 0, 0)], [0, 0, 1, 1], [1e-13, 1]);
        var point = new Coordinate3(1, 1, 0);
        Action collapsed = () => CurveOperations.FindClosestPoint(line, point, Tolerance);
        Action smallCircle = () => CurveOperations.FindClosestPoint(circle, point, Tolerance);
        Action badWeight = () => CurveOperations.FindClosestPoint(spline, point, Tolerance);
        await Assert.That(collapsed).Throws<ArgumentException>();
        await Assert.That(smallCircle).Throws<ArgumentException>();
        await Assert.That(badWeight).Throws<ArgumentException>();
    }

    private static async Task AssertHit(CurvePointRecord? nearest, double parameter, Coordinate3 point, double distance)
    {
        await Assert.That(nearest.HasValue).IsTrue();
        var hit = nearest!.Value;
        await Assert.That(hit.Parameter).IsEqualTo(parameter).Within(1e-8);
        await Assert.That(Distance(hit.Point, point)).IsLessThan(1e-8);
        await Assert.That(hit.Distance).IsEqualTo(distance).Within(1e-9);
    }

    private static double Distance(Coordinate3 a, Coordinate3 b) =>
        new Point3d(a.X, a.Y, a.Z).OffsetFrom(new(b.X, b.Y, b.Z)).Length;
}
