namespace TedToolkit.Geometry.Tests.TrimImageRadiusTests;

internal sealed class ClearsTests
{
    /// <summary>Certifies a latitude across rational sphere spans at half its radius and refuses twice its radius.</summary>
    [Test]
    [Arguments(1e-6)]
    [Arguments(.5)]
    [Arguments(1 - 1e-6)]
    public async Task Should_bound_latitudes_near_and_away_from_the_poles(double fraction)
    {
        var surface = BrepPrimitives.CreateSphere(Frame3d.Identity, 6).Faces[0].NurbsForm;
        var chart = surface.ActiveSurfaceBounds;
        var v = chart.V.Evaluate(fraction);
        var trim = new BSplineCurve(1,
            [new(chart.U.Evaluate(.1), v, 0), new(chart.U.Evaluate(.7), v, 0)], [0, 0, 1, 1]);
        var point = surface.Evaluate(chart.U.Evaluate(.4), v);
        var radius = new Vector3d(point.X, point.Y, 0).Length;

        await Assert.That(TrimImageRadius.Clears(trim, surface, new(0, 1), .5 * radius, default)).IsTrue();
        await Assert.That(TrimImageRadius.Clears(trim, surface, new(0, 1), 2 * radius, default)).IsFalse();
    }

    /// <summary>Certifies both meridians on the seam even when a trim endpoint lies on the pole and chart boundary.</summary>
    [Test]
    [Arguments(0d, false)]
    [Arguments(1d, true)]
    public async Task Should_bound_a_meridian_that_starts_at_a_chart_corner(double longitude, bool north)
    {
        var surface = BrepPrimitives.CreateSphere(Frame3d.Identity, 6).Faces[0].NurbsForm;
        var chart = surface.ActiveSurfaceBounds;
        var u = chart.U.Evaluate(longitude);
        var from = north ? chart.Max.Y : chart.Min.Y;
        var to = chart.V.Evaluate(north ? .97 : .03);
        var trim = new BSplineCurve(3, [new(u, from, 0), new(u, double.Lerp(from, to, 1d / 3), 0),
            new(u, double.Lerp(from, to, 2d / 3), 0), new(u, to, 0)], [0, 0, 0, 0, 1, 1, 1, 1]);

        await Assert.That(TrimImageRadius.Clears(trim, surface, new(0, 1), 3, default)).IsTrue();
        await Assert.That(TrimImageRadius.Clears(trim, surface, new(0, 1), 12, default)).IsFalse();
    }

    /// <summary>Accepts a smooth knot with unequal speeds and refuses a corner and a rational parameter trim.</summary>
    [Test]
    public async Task Should_check_interior_joins_before_certifying_polynomial_pieces()
    {
        var surface = new BSplineSurface(1, 1, [new(0, 0, 0), new(0, 1, 0), new(1, 0, 0), new(1, 1, 0)],
            [0, 0, 1, 1], [0, 0, 1, 1]);
        var tangent = new BSplineCurve(1, [new(.1, .1, 0), new(.5, .1, 0), new(.7, .1, 0)], [0, 0, .5, 1, 1]);
        var corner = new BSplineCurve(1, [new(.1, .1, 0), new(.5, .1, 0), new(.5, .5, 0)], [0, 0, .5, 1, 1]);
        var rational = new BSplineCurve(1, [new(.1, .1, 0), new(.5, .1, 0)], [0, 0, 1, 1], [1, .5]);

        await Assert.That(TrimImageRadius.Clears(tangent, surface, new(0, 1), 1, default)).IsTrue();
        await Assert.That(TrimImageRadius.Clears(corner, surface, new(0, 1), 1, default)).IsFalse();
        await Assert.That(TrimImageRadius.Clears(rational, surface, new(0, 1), 1, default)).IsFalse();
    }
}
