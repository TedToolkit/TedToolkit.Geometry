namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class NurbsSurfaceSeedParityTests
{
    // The pinned nurbs-grid-mesh/src/surface.rs::seed_near keeps the first minimum.
    [Test]
    [Arguments(1d, .5)]
    [Arguments(1e154, 1e155)]
    public async Task Should_use_the_first_control_point_when_squared_distances_tie(double endX, double targetX)
    {
        var surface = new BSplineSurface(1, 1,
            [new(0, 0, 0), new(0, 1, 0), new(endX, 0, 0), new(endX, 1, 0)],
            [0, 0, 1, 1], [0, 0, 1, 1]);

        var seed = surface.GetNearestControlPointSeed(new(targetX, .5, 0));

        await Assert.That(seed).IsEqualTo(new Point2d(0, 0));
    }

    [Test]
    public async Task Should_sum_the_seed_knot_window_in_order_before_dividing()
    {
        var controls = new Point3d[14];
        for (var i = 0; i < controls.Length / 2; i++)
        {
            controls[i * 2] = new(i, 0, 0);
            controls[i * 2 + 1] = new(i, 1, 0);
        }
        var surface = new BSplineSurface(3, 1, controls,
            [-2e16, -2e16, -2e16, -2e16, -1e16, 1, 1e16, 2e16, 2e16, 2e16, 2e16], [0, 0, 1, 1]);

        // The chosen pole's U window is [-1e16, 1, 1e16]. The middle term rounds away.
        var seed = surface.GetNearestControlPointSeed(new(3, 0, 0));

        await Assert.That(seed).IsEqualTo(new Point2d(0, 0));
    }
}
