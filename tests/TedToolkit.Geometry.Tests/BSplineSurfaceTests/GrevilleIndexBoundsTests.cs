namespace TedToolkit.Geometry.Tests.BSplineSurfaceTests;

internal sealed class GrevilleIndexBoundsTests
{
    [Test]
    public async Task Should_bound_the_signed_knot_window_before_averaging()
    {
        double[] knots = [2, 2, 2, 5, 5, 5];
        await Assert.That(SplineKnots.TryGetGrevilleAbscissa(knots, 2, 1, out var interior)).IsTrue();
        await Assert.That(interior).IsEqualTo(3.5);
        await Assert.That(SplineKnots.TryGetGrevilleAbscissa(knots, 2, 3, out var lastWindow)).IsTrue();
        await Assert.That(lastWindow).IsEqualTo(5d);

        foreach (var (degree, index) in new (int Degree, int Index)[]
                 { (2, -1), (2, 4), (0, 0), (2, int.MaxValue), (int.MaxValue, int.MaxValue) })
        {
            await Assert.That(SplineKnots.TryGetGrevilleAbscissa(knots, degree, index, out var parameter)).IsFalse();
            await Assert.That(parameter).IsEqualTo(0d);
        }
    }

    [Test]
    public async Task Should_validate_each_greville_grid_axis_before_reading_its_knots()
    {
        var surface = new BSplineSurface(2, 1,
            [new(0, 0, 0), new(0, 1, 0), new(1, 0, 0), new(1, 1, 0), new(2, 0, 0), new(2, 1, 0)],
            [2, 2, 2, 5, 5, 5], [-4, -4, 6, 6]);

        await Assert.That(surface.GetGrevilleCoordinates(1, 0)).IsEqualTo(new Point2d(3.5, -4));
        await Assert.That(surface.GetGrevilleCoordinates(2, 1)).IsEqualTo(new Point2d(5, 6));

        foreach (var index in new[] { -1, surface.ControlPointCountU, int.MaxValue })
        {
            var error = await Assert.That(() => surface.GetGrevilleCoordinates(index, 0)).Throws<ArgumentOutOfRangeException>();
            await Assert.That(error?.ParamName).IsEqualTo("uIndex");
        }
        foreach (var index in new[] { -1, surface.ControlPointCountV, int.MaxValue })
        {
            var error = await Assert.That(() => surface.GetGrevilleCoordinates(0, index)).Throws<ArgumentOutOfRangeException>();
            await Assert.That(error?.ParamName).IsEqualTo("vIndex");
        }
    }
}
