namespace TedToolkit.Geometry.Tests;

internal sealed class FindSpeedMinimaTests
{
    /// <summary>Checks that constant speeds on either side of a knot retain their intervals and derivative units.</summary>
    [Test]
    public async Task Should_keep_the_two_constant_speed_ranges()
    {
        var curve = new BSplineCurve(1, [new(0, 0, 0), new(1, 0, 0), new(3, 0, 0)], [0, 0, .5, 1, 1], [2, 2, 2]);
        var all = curve.FindSpeedMinima();
        await Assert.That(all.Length).IsEqualTo(2);
        await Assert.That(all[0].Parameters).IsEqualTo(new ParameterInterval(0, .5));
        await Assert.That(all[0].Speed).IsEqualTo(2);
        await Assert.That(all[1].Parameters).IsEqualTo(new ParameterInterval(.5, 1));
        await Assert.That(all[1].Speed).IsEqualTo(4);
    }

    /// <summary>Checks an interval cut with a speed minimum at the requested boundary.</summary>
    [Test]
    public async Task Should_measure_the_search_boundary_in_the_original_parameter_units()
    {
        var curve = FindFirstLowSpeedTests.Curve(0);
        var minimum = curve.FindSpeedMinima(new(.6, .9)).Single();
        await Assert.That(minimum.Parameters).IsEqualTo(new ParameterInterval(.6, .6));
        await Assert.That(minimum.Speed).IsEqualTo(.8).Within(1e-12);
        await Assert.That(minimum.Side).IsEqualTo(SplineKnotSide.Right);
    }
}
