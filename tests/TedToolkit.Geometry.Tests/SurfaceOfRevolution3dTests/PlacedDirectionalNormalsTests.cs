namespace TedToolkit.Geometry.Tests.SurfaceOfRevolution3dTests;

internal sealed class PlacedDirectionalNormalsTests
{
    private static readonly Point3d Origin = new(3, -2, 5);
    private static readonly Point3d Rim = new(13, -2, 15);
    private static readonly Vector3d Axis = new(0, 0, 2);
    private static ReadOnlySpan<double> QuadraticKnots => [0, 0, 0, 1, 1, 1];
    private static ReadOnlySpan<double> CubicKnots => [0, 0, 0, 0, 1, 1, 1, 1];

    [Test]
    [Arguments("analytic-cone", false, false)]
    [Arguments("analytic-mirrored", true, false)]
    [Arguments("analytic-swapped", true, true)]
    public async Task Should_match_the_analytic_cone_after_placement_and_parameter_exchange(string fixture, bool mirror, bool swap)
    {
        var native = (await ReadNative())[fixture];
        var placement = mirror
            ? new Transform3d(new(30, -40, 50), new(-2, 0, .2), new(.25, 3, 0), new(0, .4, .5))
            : Transform3d.Identity;
        var profile = new BSplineCurve(2, [Origin, Origin, Rim], QuadraticKnots);
        var surface = new PlacedRevolutionSurface3d(profile, Origin, Axis, placement, profileParameterFirst: !swap);
        var sample = 0;
        foreach (var (t, angle, dt, da) in new[] { (0d, 0d, 1d, 0d), (0, .4, 1, .3), (0, 6.5, .5, -.2),
            (0, -12, 1, 0), (.4, -2.3, .2, 1) })
        {
            var uv = swap ? new Point2d(angle, t) : new(t, angle);
            var direction = swap ? new Vector2d(da, dt) : new(dt, da);
            var normal = await Compare(surface, native, sample++, uv, direction);
            var (sin, cos) = Math.SinCos(angle);
            var unplaced = new Vector3d(-cos, -sin, 1).Scale(swap ? -1 : 1);
            await Assert.That(placement.Transpose().TryInverseTransform(unplaced, out var mapped)).IsTrue();
            await Assert.That(normal.Subtract(mapped.Divide(mapped.Length)).Length).IsLessThan(1e-11);
        }
    }

    [Test]
    public async Task Should_refuse_a_signed_profile_when_its_evaluated_weight_is_uncertain()
    {
        var native = (await ReadNative())["analytic-weight"];
        var profile = new HomogeneousBSplineCurve(2,
        [
            HomogeneousPoint3d.FromCartesian(Origin), HomogeneousPoint3d.FromCartesian(Origin, -1),
            HomogeneousPoint3d.FromCartesian(Rim),
        ], QuadraticKnots);
        var surface = Surface(profile);
        var i = 0;
        foreach (var t in new[] { 0d, .25, .5, .5 + 1e-9, .8 })
            await Compare(surface, native, i++, new(t, .7), new(1, .2));
    }

    [Test]
    public async Task Should_classify_the_angular_isocurve_with_reach_in_placed_coordinates()
    {
        var native = (await ReadNative())["analytic-line-reach"];
        var placement = new Transform3d(default, new(2, 0, 0), new(0, 2, 0), new(0, 0, 1));
        var surface = Surface(new LineSegment3d(Origin, Rim), placement);
        var i = 0;
        foreach (var (t, reach) in new[] { (0d, 0d), (.02, .79), (.02, .81) })
            await Compare(surface, native, i++, new(t, .7), new(1, 0), reach);
    }

    [Test]
    public async Task Should_refuse_orders_above_three_and_singular_placement()
    {
        var native = (await ReadNative())["analytic-refusals"];
        var cubic = Surface(new BSplineCurve(3, [Origin, Origin, Origin, Rim], CubicKnots));
        var singular = Surface(new BSplineCurve(2, [Origin, Origin, Rim], QuadraticKnots),
            new Transform3d(default, new(1, 0, 0), new(0, 1, 0), new(1, 1, 0)));
        await Compare(cubic, native, 0, new(0, .7), new(1, 0));
        await Compare(singular, native, 1, new(0, .7), new(1, 0));
        await Assert.That(cubic.TryEvaluateNormalAlong(0, .7, default, out var none, out var order)).IsFalse();
        await Assert.That(none).IsEqualTo(default(Vector3d));
        await Assert.That(order).IsEqualTo(-1);
    }

    [Test]
    public async Task Should_wrap_closed_profile_parameters_before_reading_the_derivatives()
    {
        var native = (await ReadNative())["analytic-periodic-profile"];
        var profile = new BSplineCurve(3, [Origin, new(5, -2, 12), new(9, -2, 8), Origin], CubicKnots);
        var surface = Surface(profile);
        var expected = await Compare(surface, native, 0, new(.2, .7), new(1, 0));
        var later = await Compare(surface, native, 1, new(1.2, .7), new(1, 0));
        var earlier = await Compare(surface, native, 2, new(-.8, .7), new(1, 0));
        await Assert.That(later.Subtract(expected).Length).IsLessThan(1e-13);
        await Assert.That(earlier.Subtract(expected).Length).IsLessThan(1e-13);
    }

    [Test]
    public async Task Should_classify_a_clipped_profile_in_the_swapped_parameter_order()
    {
        var native = (await ReadNative())["analytic-clipped-profile"];
        var profile = new BSplineCurve(1, [Origin, Origin, Rim], [0, 0, .5, 1, 1]);
        var placement = new Transform3d(new(30, -40, 50), new(-2, 0, .2), new(.25, 3, 0), new(0, .4, .5));
        var surface = new PlacedRevolutionSurface3d(profile, Origin, Axis, placement);
        ParameterInterval?[] ranges = [new(0, .5), new(.1, .4), new(.25, .75), null, new(2, 3)];
        for (var i = 0; i < ranges.Length; i++)
        {
            var classified = surface.TryClassifyCollapsedIsocurve(SurfaceParameterAxis.V, .7, out var isCollapsed, ranges[i]);
            await Assert.That(classified ? (isCollapsed ? 1d : 0d) : -1).IsEqualTo(native[i]);
        }
        await Assert.That(surface.TryClassifyCollapsedIsocurves(.7, .25, out var axes)).IsTrue();
        await Assert.That(axes).IsEqualTo(SurfaceSingularDirections.U);
        await Assert.That(surface.TryClassifyCollapsedIsocurve(SurfaceParameterAxis.U, .25, out var angular)).IsTrue();
        await Assert.That(angular).IsTrue();
    }

    [Test]
    public async Task Should_rotate_a_pole_normal_with_the_axis()
    {
        var profile = new BSplineCurve(2, [Permute(Origin), Permute(Origin), Permute(Rim)], QuadraticKnots);
        var surface = new PlacedRevolutionSurface3d(profile, Permute(Origin), new(2, 0, 0), Transform3d.Identity, true);
        const double angle = .7;
        await Assert.That(surface.TryEvaluateNormalAlong(0, angle, new(1, .3), out var normal, out var order)).IsTrue();
        await Assert.That(order).IsEqualTo(3);
        var expected = new Vector3d(1, -Math.Cos(angle), -Math.Sin(angle)).Divide(Math.Sqrt(2));
        await Assert.That(normal.Subtract(expected).Length).IsLessThan(1e-13);

        static Point3d Permute(Point3d p) => new(p.Z, p.X, p.Y);
    }

    private static PlacedRevolutionSurface3d Surface(ICurve3d profile, Transform3d placement = default) =>
        new(profile, Origin, Axis, placement, profileParameterFirst: true);

    private static async Task<Vector3d> Compare(PlacedRevolutionSurface3d surface, double[] native, int sample,
        Point2d uv, Vector2d direction, double reach = 0)
    {
        var classified = surface.TryClassifyCollapsedIsocurves(uv.X, uv.Y, out var axes, reach);
        var evaluated = surface.TryEvaluateNormalAlong(uv.X, uv.Y, direction, out var normal, out var order, reach);
        var i = 5 * sample;
        await Assert.That(classified ? (double)axes : -1).IsEqualTo(native[i]);
        await Assert.That(evaluated).IsEqualTo(native[i + 1] >= 0);
        await Assert.That((double)order).IsEqualTo(native[i + 1]);
        await Assert.That(normal.Subtract(new Vector3d(native[i + 2], native[i + 3], native[i + 4])).Length).IsLessThan(1e-10);
        return normal;
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("corner_normals", "TEDTOOLKIT_CORNER_NORMALS_SOLIDCORE_REFERENCE");
}
