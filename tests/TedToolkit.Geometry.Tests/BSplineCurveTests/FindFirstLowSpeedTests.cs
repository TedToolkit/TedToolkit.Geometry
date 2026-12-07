namespace TedToolkit.Geometry.Tests;

internal sealed class FindFirstLowSpeedTests
{
    /// <summary>Compares the parameter, magnitude and threshold of each recorded native low-speed report.</summary>
    [Test]
    [Arguments(0)]
    [Arguments(1)]
    [Arguments(2)]
    [Arguments(3)]
    [Arguments(4)]
    [Arguments(5)]
    [Arguments(6)]
    [Arguments(7)]
    [Arguments(8)]
    public async Task Should_match_native_low_speed_validation(int scenario)
    {
        var native = (await CurvatureSampleReference.Read())[$"spline-low-speed-{scenario}"];
        var curve = Curve(scenario);
        var found = curve.FindFirstLowSpeed();
        await Assert.That(found.HasValue).IsEqualTo(native[0] != 0);
        if (found is { } issue)
        {
            await Assert.That(issue.Minimum.Parameters.Length).IsEqualTo(0);
            await Assert.That(issue.Minimum.Parameters.Min).IsEqualTo(native[1]).Within(1e-7);
            await Assert.That(issue.Minimum.Speed).IsEqualTo(native[2]).Within(1e-7);
            await Assert.That(issue.Tolerance).IsEqualTo(native[3]).Within(1e-11);
        }
        if (scenario == 2)
        {
            var central = curve.FindSpeedMinima().Single();
            await Assert.That(central.Parameters.Min).IsEqualTo(.5).Within(1e-12);
            await Assert.That(central.Speed).IsEqualTo(.01).Within(1e-12);
        }
        var domain = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
        var wire = new Brep([new(curve.Evaluate(domain.Min)), new(curve.Evaluate(domain.Max))],
            [new(curve, domain, new(0), new(1))], [], [], [new(new(0), [], [new(0)])], [new(true, [new(0)])]);
        var check = wire.CheckEdgeGeometry(new(0));
        await Assert.That(check.LowSpeedIssue).IsEqualTo(found);
        await Assert.That((check.Issues & BrepEdgeGeometryIssues.LowSplineSpeed) != 0).IsEqualTo(found.HasValue);
    }

    internal static BSplineCurve Curve(int scenario)
    {
        var dy = scenario is 1 or 8 ? 1e-5 : scenario == 2 ? 1e-2 : 0;
        Point3d[] points = scenario switch
        {
            3 => [default, default, new(1, 0, 0)],
            5 => [new(.37 * .37, 0, 0), new(.37 * .37 - .37, 0, 0), new(.63 * .63, 0, 0)],
            6 => [new(3, 0, 0), new(2, 0, 0), new(1, 0, 0), new(-1, 0, 0), new(1, 0, 0)],
            7 => [new(1e-6, 0, 0), new(-1e-6, 0, 0), new(1e-6, 0, 0)],
            _ => [new(1, 0, 0), new(-1, dy / 2, 0), new(1, dy, 0)],
        };
        double[] knots = scenario switch
        {
            5 => [3, 3, 3, 7, 7, 7],
            6 => [0, 0, 0, .5, .5, 1, 1, 1],
            _ => [0, 0, 0, 1, 1, 1],
        };
        return new(2, points, knots, scenario is 4 or 8 ? [1, .6, 1] : []);
    }
}
