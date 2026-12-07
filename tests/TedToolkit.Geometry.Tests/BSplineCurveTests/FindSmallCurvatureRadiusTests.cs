namespace TedToolkit.Geometry.Tests;

internal sealed class FindSmallCurvatureRadiusTests
{
    /// <summary>Compares regular, straight, rational, and stationary-end curves with the native radius check.</summary>
    [Test]
    [Arguments(0)]
    [Arguments(1)]
    [Arguments(2)]
    [Arguments(3)]
    [Arguments(4)]
    [Arguments(5)]
    [Arguments(7)]
    [Arguments(8)]
    public async Task Should_match_native_small_radius_findings(int scenario)
    {
        var native = (await CurvatureSampleReference.Read())[$"spline-small-radius-{scenario}"];
        var curve = Curve(scenario);
        var result = curve.FindSmallCurvatureRadius();

        await Assert.That(result.HasValue).IsEqualTo(native[0] != 0);
        if (result is { } finding)
        {
            await Assert.That(finding.Tolerance).IsEqualTo(native[3]).Within(1e-12);
            await Assert.That(finding.Minimum.Parameter).IsEqualTo(native[1]).Within(1e-7);
            await Assert.That(finding.Minimum.Radius).IsEqualTo(native[2]).Within(1e-9);
        }
        if (scenario == 3)
            await Assert.That(curve.FindMinimumCurvatureRadius()).IsNull();
        if (scenario is 4 or 5)
        {
            var geometric = curve.FindMinimumCurvatureRadius();
            await Assert.That(geometric!.Value.IsLimit).IsTrue();
            await Assert.That(geometric.Value.Parameter).IsEqualTo(scenario == 4 ? 0 : 1);
            await Assert.That(geometric.Value.Radius).IsEqualTo(0);
        }
    }

    /// <summary>Checks the finite radius of a rational circle in a restricted interval.</summary>
    [Test]
    public async Task Should_preserve_the_radius_of_a_rational_circle_after_an_interval_cut()
    {
        var circle = new Circle3d(Frame3d.Identity, 2).ToBSplineCurve();
        var domain = new ParameterInterval(circle.DomainStart, circle.DomainEnd);
        var cut = new ParameterInterval(domain.Evaluate(.18), domain.Evaluate(.72));
        var result = circle.FindMinimumCurvatureRadius(cut);
        await Assert.That(result).IsNotNull();
        await Assert.That(cut.Contains(result!.Value.Parameter)).IsTrue();
        await Assert.That(result.Value.Radius).IsEqualTo(2).Within(1e-10);
    }

    internal static BSplineCurve Curve(int scenario)
    {
        var dy = scenario == 1 ? 1 : .01;
        Point3d[] points = scenario switch
        {
            3 => [default, new(.2, 0, 0), new(.5, 0, 0), new(1, 0, 0)],
            4 or 7 => [default, default, new(1d / 3, 0, 0), new(1, 1, 0)],
            5 or 8 => [new(1, 1, 0), new(1d / 3, 0, 0), default, default],
            _ => [new(1, 0, 0), new(-1, dy / 2, 0), new(1, dy, 0)],
        };
        var degree = points.Length - 1;
        var curve = new BSplineCurve(degree, points, BernsteinPolynomial.UnitKnots(points.Length), scenario == 2 ? [1, .6, 1] : []);
        return scenario is 7 or 8 ? curve.InsertKnot(scenario == 7 ? 5e-5 : 1 - 5e-5) : curve;
    }
}
