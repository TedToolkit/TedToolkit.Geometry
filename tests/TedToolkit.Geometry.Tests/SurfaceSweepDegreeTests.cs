namespace TedToolkit.Geometry.Tests;

internal sealed class SurfaceSweepDegreeTests
{
    [Test]
    public async Task Should_reject_an_unrepresentable_requested_degree_before_allocating_section_sites()
    {
        var (profile, trajectory) = ReadLinearSweep();
        var options = new SurfaceSweepOptions(Degree: int.MaxValue);

        var error = await Assert.That(() => BSplineSurface.CreateSweep(profile, trajectory, 1e-5, options: options))
            .Throws<ArgumentOutOfRangeException>();

        await Assert.That(error!.ParamName).IsEqualTo("options");
    }

    [Test]
    [Arguments("options")]
    [Arguments("profile")]
    [Arguments("trajectory")]
    public async Task Should_check_the_native_degree_limit_before_sampling_each_spline(string argument)
    {
        const int unsupportedDegree = (int)short.MaxValue + 1;
        var (profile, trajectory) = ReadLinearSweep();
        var options = new SurfaceSweepOptions(Degree: argument == "options" ? unsupportedDegree : 1);
        if (argument == "profile")
            profile = Line(new(0, 1, 0), new(0, 3, 0), unsupportedDegree);
        if (argument == "trajectory")
            trajectory = Line(default, new(4, 0, 0), unsupportedDegree);

        // The native range check precedes sweep preparation. A mismatched field makes this safe even on a regression.
        var wrongClock = new BSplineCurve(1, [new(1, 1, 1), new(1, 1, 1)], [0, 0, 2, 2]);
        var error = await Assert.That(() => BSplineSurface.CreateSweep(profile, trajectory, 1e-5, wrongClock, options))
            .Throws<ArgumentOutOfRangeException>();

        await Assert.That(error!.ParamName).IsEqualTo(argument);
    }

    [Test]
    public async Task Should_keep_the_native_upper_bound_inclusive_and_preserve_a_linear_sweep()
    {
        var (profile, trajectory) = ReadLinearSweep();
        var wrongClock = new BSplineCurve(1, [new(1, 1, 1), new(1, 1, 1)], [0, 0, 2, 2]);
        var error = await Assert.That(() => BSplineSurface.CreateSweep(profile, trajectory, 1e-5, wrongClock,
            new(Degree: short.MaxValue))).Throws<ArgumentException>();
        await Assert.That(error!.ParamName).IsEqualTo("scaleCurve");

        var sweep = BSplineSurface.CreateSweep(profile, trajectory, 1e-5, options: new(Degree: 1, InitialNormal: new(0, 0, 1)));
        await Assert.That(sweep.DegreeU).IsEqualTo(1);
        await Assert.That(sweep.DegreeV).IsEqualTo(1);
        await Assert.That(sweep.Evaluate(.5, .5)).IsEqualTo(new Point3d(2, 2, 0));
    }

    private static (BSplineCurve Profile, BSplineCurve Trajectory) ReadLinearSweep() =>
        (Line(new(0, 1, 0), new(0, 3, 0), 1), Line(default, new(4, 0, 0), 1));

    private static BSplineCurve Line(Point3d start, Point3d end, int degree)
    {
        var count = degree + 1;
        var points = new Point3d[count];
        var knots = new double[2 * count];
        var direction = end.OffsetFrom(start);
        for (var i = 0; i < points.Length; i++)
            points[i] = start.Along(direction, (double)i / degree);
        knots.AsSpan(count).Fill(1);
        return new(degree, points, knots);
    }
}
