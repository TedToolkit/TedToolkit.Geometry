namespace TedToolkit.Geometry.Tests;

internal sealed class PlanePatchCoincidenceTests
{
    private static readonly Bounds2d Unit = new(0, 0, 1, 1);
    private static readonly PlanarSurface3d Flat = new(default, new(1, 0, 0), new(0, 1, 0));

    // Finite analytic cases in fixtures/surface.plane_p1/zz_adv.json, with a tolerance of 1e-6.
    [Test]
    [Arguments("adv_1035_coin_same_1e-06_0", true, true)]
    [Arguments("adv_1044_coin_flip_1e-06_0", true, true)]
    [Arguments("adv_1053_coin_antipar_shift_1e-06_0", true, false)]
    [Arguments("adv_1062_coin_touch_edge_1e-06_0", false, false)]
    [Arguments("adv_1071_coin_touch_corner_1e-06_0", false, false)]
    [Arguments("adv_1080_coin_contains_1e-06_0", true, false)]
    [Arguments("adv_1089_coin_inside_1e-06_0", true, false)]
    [Arguments("adv_1098_coin_rot45_1e-06_0", true, false)]
    public async Task Should_distinguish_overlap_from_the_ordered_whole_patch_match(string fixture, bool overlap, bool whole)
    {
        var diagonal = Math.Sqrt(.5);
        PlanarSurface3d second = fixture switch
        {
            "adv_1035_coin_same_1e-06_0" => new(default, new(1, 0, 0), new(0, 1, 0)),
            "adv_1044_coin_flip_1e-06_0" => new(default, new(0, 1, 0), new(1, 0, 0)),
            "adv_1053_coin_antipar_shift_1e-06_0" => new(new(.5, .5, 0), new(-1, 0, 0), new(0, 1, 0)),
            "adv_1062_coin_touch_edge_1e-06_0" => new(new(1, 0, 0), new(1, 0, 0), new(0, 1, 0)),
            "adv_1071_coin_touch_corner_1e-06_0" => new(new(1, 1, 0), new(1, 0, 0), new(0, 1, 0)),
            "adv_1080_coin_contains_1e-06_0" => new(new(-1, -1, 0), new(3, 0, 0), new(0, 3, 0)),
            "adv_1089_coin_inside_1e-06_0" => new(new(.25, .25, 0), new(.5, 0, 0), new(0, .5, 0)),
            "adv_1098_coin_rot45_1e-06_0" => new(new(.5, -.2, 0), new(diagonal, diagonal, 0), new(-diagonal, diagonal, 0)),
            _ => throw new ArgumentOutOfRangeException(nameof(fixture)),
        };

        var shared = Check(Flat, second, 1e-6);
        var entire = Check(Flat, second, 1e-6, whole: true);
        await Assert.That(shared.AreCoincident).IsEqualTo(overlap);
        await Assert.That(shared.MaximumDistance).IsEqualTo(0d).Within(1e-12);
        await Assert.That(entire).IsEqualTo(new PlanePatchCoincidence(whole, whole ? 0 : -1));
    }

    [Test]
    public async Task Should_use_the_reference_size_and_report_the_last_whole_patch_corner()
    {
        var large = new PlanarSurface3d(default, new(10, 0, 0), new(0, 10, 0));
        var nearCorner = new PlanarSurface3d(new(.6, .5, 0), new(.4, 0, 0), new(0, .5, 0));
        var tilted = new PlanarSurface3d(new(.25, .25, 0), new(10, 0, .001), new(0, 10, 0));

        var match = Check(Flat, large, 1.5, whole: true);
        await Assert.That(match.AreCoincident).IsTrue();
        await Assert.That(match.MaximumDistance).IsEqualTo(Math.Sqrt(2)).Within(1e-12);
        await Assert.That(Check(large, Flat, 1.5, whole: true)).IsEqualTo(new PlanePatchCoincidence(false, -1));
        var lastCorner = Check(Flat, nearCorner, .85, whole: true);
        await Assert.That(lastCorner.AreCoincident).IsTrue();
        await Assert.That(lastCorner.MaximumDistance).IsEqualTo(Math.Sqrt(.41)).Within(1e-12);

        await Assert.That(Check(Flat, tilted, .0005)).IsEqualTo(new PlanePatchCoincidence(true, 0));
        await Assert.That(Check(tilted, Flat, .0005)).IsEqualTo(new PlanePatchCoincidence(false, -1));
    }

    [Test]
    public async Task Should_match_the_native_finite_tilt_cases()
    {
        // adv_1116_coin_tilt_1e-06_0 and adv_1118_coin_tilt_0.001_0.
        var size = double.Hypot(1, .0001);
        var tilted = new PlanarSurface3d(default, new(1 / size, 0, .0001 / size), new(0, 1, 0));

        await Assert.That(Check(Flat, tilted, 1e-6)).IsEqualTo(new PlanePatchCoincidence(false, -1));
        var accepted = Check(Flat, tilted, .001);
        await Assert.That(accepted.AreCoincident).IsTrue();
        await Assert.That(accepted.MaximumDistance).IsEqualTo(.0001 / size).Within(1e-12);
    }

    [Test]
    public async Task Should_use_the_fixed_uv_margin_and_check_the_clipped_edge_fraction()
    {
        var narrowOverlap = new PlanarSurface3d(new(1 - Math.ScaleB(1, -24), 0, 0), new(1, 0, 0), new(0, 1, 0));
        var longCrossing = new PlanarSurface3d(new(-500, .2, 0), new(1000, 0, 0), new(0, .1, 0));

        await Assert.That(Check(Flat, narrowOverlap, 0)).IsEqualTo(new PlanePatchCoincidence(false, -1));
        await Assert.That(Check(Flat, narrowOverlap, 1e-9)).IsEqualTo(new PlanePatchCoincidence(false, 0));
        await Assert.That(Check(Flat, Flat, 0)).IsEqualTo(new PlanePatchCoincidence(true, 0));
        await Assert.That(Check(Flat, longCrossing, .0005)).IsEqualTo(new PlanePatchCoincidence(true, 0));
        var shortFraction = Check(Flat, longCrossing, .002);
        await Assert.That(shortFraction.AreCoincident).IsFalse();
        await Assert.That(shortFraction.MaximumDistance).IsEqualTo(0d).Within(1e-12);
    }

    [Test]
    public async Task Should_use_the_authored_uv_domain_and_keep_the_partial_projection_distance()
    {
        var offset = new PlanarSurface3d(new(-4, 6, .001), new(2, 0, 0), new(0, 4, 0));
        var domain = new Bounds2d(2, -1.5, 2.5, -1.25);
        var inner = new PlanarSurface3d(new(.25, .25, .003), new(.25, 0, 0), new(0, .25, 0));
        var whole = SurfaceIntersections.CheckPlanePatchCoincidence(Flat, Unit, offset, domain, .001, wholeSurface: true);

        await Assert.That(whole).IsEqualTo(new PlanePatchCoincidence(true, .001));
        await Assert.That(SurfaceIntersections.CheckPlanePatchCoincidence(Flat, Unit, offset, domain, double.BitDecrement(.001)))
            .IsEqualTo(new PlanePatchCoincidence(false, -1));
        await Assert.That(Check(Flat, inner, .01)).IsEqualTo(new PlanePatchCoincidence(true, .003));
        await Assert.That(() => SurfaceIntersections.CheckPlanePatchCoincidence(Flat, Unit, offset, new(2, -1.5, 2, -1.25), .001))
            .Throws<ArgumentOutOfRangeException>();
    }

    private static PlanePatchCoincidence Check(PlanarSurface3d first, PlanarSurface3d second, double tolerance, bool whole = false) =>
        SurfaceIntersections.CheckPlanePatchCoincidence(first, Unit, second, Unit, tolerance, whole);
}
