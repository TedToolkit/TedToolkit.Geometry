namespace TedToolkit.Geometry.Tests;

internal sealed class GrazingLineAtTests
{
    /// <summary>Replays the three curve and line pairs from the pinned plane edge_grazing fixture.</summary>
    [Test]
    public async Task Should_classify_the_native_tangent_straight_and_crossing_stations()
    {
        var axis = new Line3d(default, new(2, 0, 0));
        var bent = Quadratic(new(1, 0, 0), new(1, 1, 0));
        var collinear = Quadratic(new(1, 0, 0), new(2, 0, 0));
        var crossing = new LineSegment3d(default, new(1, 1, 0));

        await Assert.That(CurveProximity.IsGrazingLineAt(bent, 0, axis) is true).IsTrue();
        await Assert.That(CurveProximity.IsGrazingLineAt(collinear, 0, axis) is false).IsTrue();
        await Assert.That(CurveProximity.IsGrazingLineAt(crossing, .5, axis) is false).IsTrue();
        await Assert.That(CurveProximity.IsGrazingLineAt(bent, 0, new(default, new(-2, 0, 0))) is true).IsTrue();
    }

    [Test]
    [Arguments(5e-5, true)]
    [Arguments(2e-4, false)]
    public async Task Should_apply_the_native_parallel_limit_in_degrees(double degrees, bool expected)
    {
        var curve = Quadratic(new(1, 0, 0), new(1, 1, 0));
        var direction = new Vector3d(1, Math.Tan(degrees * Math.PI / 180), 0);
        await Assert.That(CurveProximity.IsGrazingLineAt(curve, 0, new(default, direction))).IsEqualTo((bool?)expected);
    }

    [Test]
    public async Task Should_keep_the_parallel_angle_immediately_below_the_native_limit()
    {
        var curve = Quadratic(new(.5, 0, 0), new(1, 1, 0));
        var line = new Line3d(default, new(1, 1.7453292519961018e-6, 0));

        await Assert.That(CurveProximity.IsGrazingLineAt(curve, 0, line) is true).IsTrue();
    }

    [Test]
    public async Task Should_decline_a_speed_immediately_below_the_native_replacement_limit()
    {
        const double x = 245.71428571428572;
        const double speed = 2.713857142857143e-10;
        var curve = new BSplineCurve(2, [new(x, 0, 0), new(x, speed / 2, 0), new(x, speed, 1e5)],
            [0, 0, 0, 1, 1, 1]);

        await Assert.That(CurveProximity.IsGrazingLineAt(curve, 0, new(default, new(0, 1, 0)))).IsNull();
    }

    [Test]
    [Arguments(2.5e-13, false)]
    [Arguments(5e-13, false)]
    [Arguments(1e-12, true)]
    public async Task Should_apply_the_strict_raw_derivative_cross_threshold(double height, bool expected)
    {
        var curve = Quadratic(new(.5, 0, 0), new(1, height, 0));
        await Assert.That(CurveProximity.IsGrazingLineAt(curve, 0, new(default, new(1, 0, 0)))).IsEqualTo((bool?)expected);
    }

    [Test]
    public async Task Should_use_the_native_lower_parameter_span_and_decline_an_unavailable_station()
    {
        var curve = new BSplineCurve(2,
            [new(0, 1, 0), new(1, 0, 0), new(2, 0, 0), new(2, 1, 0), new(3, 1, 0)], [0, 0, 0, .5, .5, 1, 1, 1]);
        var line = new Line3d(new(2, 0, 0), new(1, 0, 0));

        await Assert.That(CurveProximity.IsGrazingLineAt(curve, .5, line) is true).IsTrue();
        await Assert.That(CurveProximity.IsGrazingLineAt(curve, .5, new(line.Origin, new(0, 1, 0))) is false).IsTrue();
        await Assert.That(CurveProximity.IsGrazingLineAt(curve, -1, line)).IsNull();
        await Assert.That(CurveProximity.IsGrazingLineAt(curve, .5, default)).IsNull();
        await Assert.That(CurveProximity.IsGrazingLineAt(Quadratic(default, new(2, 0, 0)), 0, line)).IsNull();
    }

    private static BSplineCurve Quadratic(Point3d middle, Point3d end) => new(2, [default, middle, end], [0, 0, 0, 1, 1, 1]);
}
