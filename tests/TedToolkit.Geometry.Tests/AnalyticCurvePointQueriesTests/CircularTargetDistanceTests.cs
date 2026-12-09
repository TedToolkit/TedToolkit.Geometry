namespace TedToolkit.Geometry.Tests.AnalyticCurvePointQueriesTests;

internal sealed class CircularTargetDistanceTests
{
    [Test]
    public async Task Should_match_native_level_crossing_points_in_the_angular_clock()
    {
        await Assert.That(Frame3d.TryCreate(new(0, 3, 0), new(1, 0, 0), new(0, 1, 0), out var frame)).IsTrue();
        var circle = new Circle3d(frame, 1);
        var options = new CurvePointSearchOptions(CurvePointQuery.AtDistance, 1e-5) { TargetDistance = .282842712474619 };
        var point = new Point3d(-1, 2.8888888888790123, 0);

        // circle.curve_p1: circle_at_distance_grid_0_4 reports the two stations on the quadratic spline carrier.
        var nativeClock = circle.ToBSplineCurve();
        double[] nativeParameters = [.4705379045025474, .5650998907639535];
        var hits = circle.SolvePoint(point, options);

        await Assert.That(hits.Length).IsEqualTo(nativeParameters.Length);
        for (var i = 0; i < hits.Length; i++)
        {
            await Assert.That(hits[i].IsRange).IsFalse();
            await Assert.That(hits[i].Point.OffsetFrom(nativeClock.Evaluate(nativeParameters[i])).Length).IsLessThan(1e-8);
            await Assert.That(hits[i].Distance).IsEqualTo(options.TargetDistance).Within(1e-12);
        }

        await Assert.That(circle.SolvePoint(new(-1, 2, 0), options)).IsEmpty();
    }

    [Test]
    [Arguments(0)]
    [Arguments(620)]
    [Arguments(-620)]
    public async Task Should_clip_the_spatial_level_to_the_arc_interval(int exponent)
    {
        var scale = Math.ScaleB(1, exponent);
        var circle = new Circle3d(default, 4 * scale);
        var arc = new CircularArc3d(circle, -Math.PI / 2, Math.PI / 2);
        var point = new Point3d(4 * scale, 0, 3 * scale);
        var options = new CurvePointSearchOptions(CurvePointQuery.AtDistance) { TargetDistance = 5 * scale };
        var hits = arc.SolvePoint(point, options);

        await Assert.That(hits.Length).IsEqualTo(2);
        await Assert.That(hits[0].Parameters.Min).IsEqualTo(-Math.PI / 3).Within(1e-14);
        await Assert.That(hits[1].Parameters.Min).IsEqualTo(Math.PI / 3).Within(1e-14);
        var retained = arc.SolvePoint(point, options, new ParameterInterval(0, Math.PI / 2)).Single();
        await Assert.That(retained.Parameters.Min).IsEqualTo(Math.PI / 3).Within(1e-14);
        await Assert.That(retained.Distance / scale).IsEqualTo(5d).Within(1e-14);
    }

    [Test]
    public async Task Should_keep_two_near_contact_hits_in_a_shifted_angular_interval()
    {
        var arc = new CircularArc3d(new Circle3d(default, 1), -1, 1);
        var options = new CurvePointSearchOptions(CurvePointQuery.AtDistance) { TargetDistance = 1e-9 };
        var hits = arc.SolvePoint(new(1, 0, 0), options);

        await Assert.That(hits.Length).IsEqualTo(2);
        await Assert.That(hits[0].Parameters.Min).IsEqualTo(-1e-9).Within(1e-24);
        await Assert.That(hits[1].Parameters.Min).IsEqualTo(1e-9).Within(1e-24);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_keep_a_level_crossing_immediately_inside_a_one_sided_arc(bool wrapped)
    {
        var circle = new Circle3d(default, 1);
        var start = wrapped ? -Math.PI : 0;
        var parameter = wrapped ? Math.BitIncrement(start) : 1e-15;
        var point = new Point3d(wrapped ? -1 : 1, 0, 0);
        var distance = wrapped ? circle.Evaluate(parameter).OffsetFrom(point).Length : 1e-15;
        var arc = new CircularArc3d(circle, start, start + 1);
        var options = new CurvePointSearchOptions(CurvePointQuery.AtDistance) { TargetDistance = distance };

        var hit = arc.SolvePoint(point, options).Single();

        await Assert.That(hit.Parameters.Min).IsGreaterThan(start);
        await Assert.That(hit.Parameters.Min).IsEqualTo(parameter).Within(1e-30);
    }

    [Test]
    public async Task Should_preserve_two_small_level_displacements_about_the_antipode()
    {
        var arc = new CircularArc3d(new Circle3d(default, .5), -1, 1);
        var options = new CurvePointSearchOptions(CurvePointQuery.AtDistance) { TargetDistance = 1 };
        var hits = arc.SolvePoint(new(-.5, 0, 1e-18), options);
        var opening = 2 * Math.Asin(1e-18);

        await Assert.That(hits.Length).IsEqualTo(2);
        await Assert.That(hits[0].Parameters.Min).IsEqualTo(-opening).Within(1e-33);
        await Assert.That(hits[1].Parameters.Min).IsEqualTo(opening).Within(1e-33);
        await Assert.That(hits[0].Distance).IsEqualTo(1d);
        await Assert.That(hits[1].Distance).IsEqualTo(1d);
    }

    [Test]
    public async Task Should_retain_both_parameters_at_an_exact_periodic_seam_hit()
    {
        var circle = new Circle3d(default, 1);
        var options = new CurvePointSearchOptions(CurvePointQuery.AtDistance) { TargetDistance = 1 };
        var hits = circle.SolvePoint(new(2, 0, 0), options);

        await Assert.That(hits.Length).IsEqualTo(2);
        await Assert.That(hits[0].Parameters.Min).IsEqualTo(0d);
        await Assert.That(hits[1].Parameters.Min).IsEqualTo(Math.Tau);
        await Assert.That(hits[0].Point).IsEqualTo(hits[1].Point);
    }

    [Test]
    [Arguments(-1)]
    [Arguments(1)]
    public async Task Should_recover_an_exact_hit_on_a_large_angular_clock(int direction)
    {
        var circle = new Circle3d(default, 1);
        var start = Math.ScaleB(1, 50) + 7.5;
        var parameter = direction * (start + .25);
        var interval = direction > 0 ? new ParameterInterval(start, start + .5) : new ParameterInterval(-start - .5, -start);
        var point = new Point3d(2, 0, .5);
        var distance = circle.Evaluate(parameter).OffsetFrom(point).Length;
        var options = new CurvePointSearchOptions(CurvePointQuery.AtDistance) { TargetDistance = distance };

        var hit = circle.SolvePoint(point, options, interval).Single();

        await Assert.That(hit.Parameters.Min).IsEqualTo(parameter);
        await Assert.That(hit.Distance).IsEqualTo(distance);
    }

    [Test]
    public async Task Should_keep_an_axial_range_and_a_single_tangent_hit()
    {
        var circle = new Circle3d(default, 4);
        var options = new CurvePointSearchOptions(CurvePointQuery.AtDistance, SingleResult: true) { TargetDistance = 5 };
        var axial = circle.SolvePoint(new(0, 0, 3), options).Single();
        await Assert.That(axial.Parameters).IsEqualTo(new ParameterInterval(0, Math.Tau));
        await Assert.That(axial.Distance).IsEqualTo(5d);

        var tangent = circle.SolvePoint(new(0, 4, 3), options with { TargetDistance = 3, SingleResult = false }).Single();
        await Assert.That(tangent.Parameters).IsEqualTo(new ParameterInterval(Math.PI / 2));
        await Assert.That(tangent.Distance).IsEqualTo(3d);
    }
}
