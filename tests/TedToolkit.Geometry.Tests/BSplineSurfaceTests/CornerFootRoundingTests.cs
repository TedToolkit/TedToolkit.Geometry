namespace TedToolkit.Geometry.Tests;

internal sealed class CornerFootRoundingTests
{
    // Source cases in solidcore-kernel/src/blend/blend_corner/patch.rs, including #33211.
    [Test]
    [Arguments(.125, .25)]
    [Arguments(.5, .5)]
    [Arguments(.875, .75)]
    public async Task Should_converge_at_the_3d_rounding_floor_of_a_translated_rational_cylinder(double u, double v)
    {
        var surface = QuarterCylinder();
        var exact = surface.Evaluate(u, v);
        var foot = BSplineSurface.FindCornerFoot(surface, exact, new(u + .001, v - .001));
        await Assert.That(foot.HasValue).IsTrue();
        var parameters = foot.GetValueOrDefault();
        await Assert.That(surface.Evaluate(parameters.X, parameters.Y).OffsetFrom(exact).Length).IsLessThan(1e-9);
    }

    [Test]
    public async Task Should_not_accept_a_stalled_off_surface_iterate_near_the_cylinder_axis()
    {
        var surface = QuarterCylinder();
        var query = new Point3d(100000.25, -200000 + 1e-9, 50000);
        var nearest = surface.Evaluate(.5, 0);
        var foot = BSplineSurface.FindCornerFoot(surface, query, new(.5, .4));
        // As in the native case, refusal is allowed when this local search cannot converge within its work bound.
        await Assert.That(foot is not { } parameters ||
            surface.Evaluate(parameters.X, parameters.Y).OffsetFrom(nearest).Length < 1e-6).IsTrue();
    }

    [Test]
    public async Task Should_continue_after_a_domain_cut_and_solve_along_the_held_side()
    {
        var surface = new BSplineSurface(1, 1,
            [new(0, 0, 0), new(-1, 1, 0), new(1, 0, 0), new(0, 1, 0)], [0, 0, 1, 1], [0, 0, 1, 1]);
        var foot = BSplineSurface.FindCornerFoot(surface, new(-.1, 1.2, 0), new(1 - 1e-13, 1 - 1e-13));
        await Assert.That(foot.HasValue).IsTrue();
        var parameters = foot.GetValueOrDefault();
        await Assert.That(Math.Abs(parameters.X - .9)).IsLessThan(1e-12);
        await Assert.That(parameters.Y).IsEqualTo(1d);

        var sheared = new BSplineSurface(2, 1,
            [new(0, 0, 0), new(1, 1, 0), new(.5, 0, 0), new(1.5, 1, 0), new(1, 0, .5), new(2, 1, .5)],
            [0, 0, 0, 1, 1, 1], [0, 0, 1, 1]);
        var corner = BSplineSurface.FindCornerFoot(sheared, new(2 + 1e-10, 1 + 1e-10, .5), new(.5, .5));
        await Assert.That(corner.HasValue).IsTrue();
        await Assert.That(corner.GetValueOrDefault()).IsEqualTo(new Point2d(1, 1));
        var side = BSplineSurface.FindCornerFoot(sheared, new(1.5, 1.5, .125), new(.5, .5));
        await Assert.That(side.HasValue).IsTrue();
        await Assert.That(Math.Abs(side.GetValueOrDefault().X - .5)).IsLessThan(1e-12);
        await Assert.That(side.GetValueOrDefault().Y).IsEqualTo(1d);
    }

    [Test]
    public async Task Should_accept_a_stationary_clamped_iterate_and_refuse_singular_normal_equations()
    {
        var surface = new BSplineSurface(1, 1,
            [new(-.5, 0, 0), new(-1.5, 1, 0), new(.5, 0, 0), new(-.5, 1, 0)], [0, 0, 1, 1], [0, 0, 1, 1]);
        var seed = new Point2d(.5, 0);
        var stationary = BSplineSurface.FindCornerFoot(surface, new(-1e-30, -1e-30, 0), seed);
        await Assert.That(stationary.HasValue).IsTrue();
        await Assert.That(stationary.GetValueOrDefault()).IsEqualTo(seed);

        var degenerate = new BSplineSurface(1, 1,
            [new(0, 0, 0), new(1, 0, 0), new(1, 0, 0), new(2, 0, 0)], [0, 0, 1, 1], [0, 0, 1, 1]);
        await Assert.That(BSplineSurface.FindCornerFoot(degenerate, new(1, 0, 0), new(.5, .5))).IsNull();
        await Assert.That(() => BSplineSurface.FindCornerFoot(surface, default, new(.5, .5), new(true)))
            .Throws<OperationCanceledException>();
    }

    [Test]
    public async Task Should_preserve_an_ordinary_supported_planar_corner_through_the_public_entry()
    {
        var support = new BSplineSurface(1, 1,
            [new(0, 0, 0), new(0, 1, 0), new(1, 0, 0), new(1, 1, 0)], [0, 0, 1, 1], [0, 0, 1, 1]);
        var patch = BSplineSurface.CreateCoonsCornerPatch(Side(0, 0, 1, 0), Side(0, 1, 1, 1),
            Side(0, 0, 0, 1), Side(1, 0, 1, 1), tangencyToleranceRadians: 0);
        await Assert.That(patch.ControlPointCountU).IsEqualTo(4);
        await Assert.That(patch.ControlPointCountV).IsEqualTo(4);
        await Assert.That(patch.Evaluate(.37, .52).OffsetFrom(new(.37, .52, 0)).Length).IsLessThan(2e-13);

        CoonsCornerSide Side(double ax, double ay, double bx, double by)
        {
            var line = new BSplineCurve(1, [new(ax, ay, 0), new(bx, by, 0)], [0, 0, 1, 1]);
            return new(line, new CurveOnSurface(support, line));
        }
    }

    private static BSplineSurface QuarterCylinder()
    {
        const double x = 100000, y = -200000, z = 50000, radius = .051, length = .5;
        var weight = Math.Sqrt(.5);
        // The native CPoint grid stores weighted homogeneous coordinates; this constructor takes Cartesian points.
        return new(1, 2,
            [new(x, y + radius, z), new(x, y + radius, z + radius), new(x, y, z + radius),
                new(x + length, y + radius, z), new(x + length, y + radius, z + radius), new(x + length, y, z + radius)],
            [0, 0, 1, 1], [0, 0, 0, 1, 1, 1], [1, weight, 1, 1, weight, 1]);
    }
}
