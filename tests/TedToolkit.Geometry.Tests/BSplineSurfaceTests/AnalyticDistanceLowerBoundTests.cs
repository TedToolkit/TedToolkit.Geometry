namespace TedToolkit.Geometry.Tests.BSplineSurfaceTests;

internal sealed class AnalyticDistanceLowerBoundTests
{
    [Test]
    [Arguments("radial-cylinder")]
    [Arguments("radial-cone")]
    [Arguments("radial-sphere")]
    [Arguments("radial-torus")]
    [Arguments("swept-extrusion")]
    [Arguments("swept-revolution")]
    [Arguments("swept-revolution-swapped")]
    public async Task Should_prove_the_clearance_at_the_same_target_as_solidcore(string key)
    {
        var frame = Frame3d.Identity;
        var axis = new Vector3d(0, 0, 1);
        var upright = new LineSegment3d(new(2, 0, 0), new(2, 0, 4));
        (ISurface3d, Bounds2d, Point3d, double) sample = key switch
        {
            "radial-cylinder" => (new CylinderSurface3d(frame, 2), new(0, 0, Math.Tau, 4), new(3, 0, 2), 1),
            "radial-cone" => (new ConeSurface3d(frame, 1, Math.PI / 4), new(0, 0, Math.Tau, 2),
                new(3, 0, .25), 1.75 / Math.Sqrt(2)),
            "radial-sphere" => (new SphereSurface3d(frame, 2), new(0, -Math.PI / 2, Math.Tau, Math.PI / 2),
                new(3, 4, 0), 3),
            "radial-torus" => (new TorusSurface3d(frame, 3, 1), new(0, 0, Math.Tau, Math.Tau), new(5, 0, 0), 1),
            "swept-extrusion" => (new LinearExtrusionSurface3d(new LineSegment3d(default, new(2, 0, 0)), new(0, 1, 0)),
                new(0, 0, 1, 1), new(1, .5, 2), 2),
            "swept-revolution" => (new PlacedRevolutionSurface3d(upright, default, axis, Transform3d.Identity),
                new(0, 0, Math.Tau, 1), new(3, 0, 2), 1),
            "swept-revolution-swapped" => (new PlacedRevolutionSurface3d(upright, default, axis, Transform3d.Identity,
                profileParameterFirst: true), new(0, 0, 1, Math.Tau), new(3, 0, 2), 1),
            _ => throw new ArgumentOutOfRangeException(nameof(key)),
        };
        var (surface, window, point, exact) = sample;
        var rows = await SolidCoreReference.ReadObservations("surface_distance_bounds",
            "TEDTOOLKIT_SURFACE_DISTANCE_BOUNDS_SOLIDCORE_REFERENCE");
        var native = rows[key];
        var lower = surface.GetDistanceLowerBound(point, window, native[1]);
        await Assert.That(native[0]).IsGreaterThanOrEqualTo(native[1]).And.IsLessThanOrEqualTo(exact);
        await Assert.That(lower).IsGreaterThanOrEqualTo(native[1]).And.IsLessThanOrEqualTo(exact);
    }

    [Test]
    public async Task Should_keep_the_cylinder_sector_and_support_collapsed_or_wound_windows()
    {
        var cylinder = new CylinderSurface3d(Frame3d.Identity, 2);
        var point = new Point3d(3, 0, 2);
        var exact = Math.Sqrt(13);
        var target = exact - 1e-9;
        var sector = cylinder.GetDistanceLowerBound(point, new(Math.PI / 2, 0, Math.PI, 4), target);
        var wound = cylinder.GetDistanceLowerBound(point, new(-2 * Math.Tau, 0, 3 * Math.Tau, 4), .999999);
        var collapsed = cylinder.GetDistanceLowerBound(point, new(0, 2, 0, 2), .999999);
        await Assert.That(sector).IsGreaterThanOrEqualTo(target).And.IsLessThanOrEqualTo(exact);
        await Assert.That(wound).IsGreaterThanOrEqualTo(.999999).And.IsLessThanOrEqualTo(1);
        await Assert.That(collapsed).IsGreaterThanOrEqualTo(.999999).And.IsLessThanOrEqualTo(1);
    }

    [Test]
    public async Task Should_keep_the_signed_cone_radius_and_torus_tube_phase()
    {
        var frame = Frame3d.Identity;
        var cone = new ConeSurface3d(frame, 0, Math.PI / 4);
        var torus = new TorusSurface3d(frame, 3, 1, Math.PI / 2);
        var spindle = new ToroidalSurface3d(frame, -.5, 1);
        var coneBound = cone.GetDistanceLowerBound(new(-1.5, 1, -1.5), new(0, -2, 0, -1), .999999);
        var phaseBound = torus.GetDistanceLowerBound(new(3, 0, 3), new(0, 0, 0, 0), 1.999999);
        var signedBound = spindle.GetDistanceLowerBound(new(1.5, 0, 0), new(0, 0, 0, 0), .999999);
        await Assert.That(coneBound).IsGreaterThanOrEqualTo(.999999).And.IsLessThanOrEqualTo(1);
        await Assert.That(phaseBound).IsGreaterThanOrEqualTo(1.999999).And.IsLessThanOrEqualTo(2);
        await Assert.That(signedBound).IsGreaterThanOrEqualTo(.999999).And.IsLessThanOrEqualTo(1);
    }

    [Test]
    public async Task Should_keep_the_small_wrapped_window_of_a_closed_revolution_profile()
    {
        var circle = new Circle3d(Frame3d.Identity.Translate(new(3, 0, 0)), .5);
        var revolution = new PlacedRevolutionSurface3d(circle, default, new(0, 0, 1), Transform3d.Identity);
        var exact = Math.Sqrt(1.25 + Math.Cos(.2));
        var target = exact - 1e-6;
        var lower = revolution.GetDistanceLowerBound(new(2, 0, 0), new(0, Math.Tau - .2, 0, Math.Tau + .2), target);
        await Assert.That(lower).IsGreaterThanOrEqualTo(target).And.IsLessThanOrEqualTo(exact);
    }

    [Test]
    public async Task Should_certify_a_rational_extrusion_and_an_affinely_placed_revolution()
    {
        var circle = new Circle3d(Frame3d.Identity, 1);
        var extrusion = new LinearExtrusionSurface3d(circle, new(0, 0, 1));
        var cylinderBound = extrusion.GetDistanceLowerBound(new(2, 0, .5), new(0, 0, Math.Tau, 1), .999999);
        await Assert.That(cylinderBound).IsGreaterThanOrEqualTo(.999999).And.IsLessThanOrEqualTo(1);

        var placement = new Transform3d(new(10, -5, 3), new(2, 0, 0), new(1, 3, 0), new(0, 0, 4));
        var line = new LineSegment3d(new(3, 0, 0), new(3, 0, 2));
        var revolution = new PlacedRevolutionSurface3d(line, new(1, 0, 0), new(0, 0, 9), placement,
            profileParameterFirst: true);
        // At a quarter turn the world-space profile has X = 14 and Y = 1 over its full height.
        var placedBound = revolution.GetDistanceLowerBound(new(14, 2, 7), new(0, Math.PI / 2, 1, Math.PI / 2), .999999);
        await Assert.That(placedBound).IsGreaterThanOrEqualTo(.999999).And.IsLessThanOrEqualTo(1);
    }

    [Test]
    public async Task Should_include_the_evaluated_side_at_a_discontinuous_profile_cut()
    {
        var profile = new HomogeneousBSplineCurve(1,
            [new(new(10, 0, 0), 1), new(new(11, 0, 0), 1), new(default, 1), new(new(1, 0, 0), 1)],
            [0, 0, .5, .5, 1, 1]);
        var extrusion = new LinearExtrusionSurface3d(profile, new(0, 1, 0));
        var right = extrusion.GetDistanceLowerBound(new(0, .5, 1), new(0, 0, .5, 1), 1.1);
        await Assert.That(right).IsGreaterThanOrEqualTo(.999999).And.IsLessThanOrEqualTo(1);

        var reverse = new CompositeCurve3d([new(profile, Reversed: true)]);
        var reversedExtrusion = new LinearExtrusionSurface3d(reverse, new(0, 1, 0));
        var left = reversedExtrusion.GetDistanceLowerBound(new(11, .5, 1), new(.5, 0, .5, 1), 1.1);
        await Assert.That(left).IsGreaterThanOrEqualTo(.999999).And.IsLessThanOrEqualTo(1);
    }

    [Test]
    public async Task Should_reject_an_unsupported_surface_and_a_window_outside_an_open_profile()
    {
        var extrusion = new LinearExtrusionSurface3d(new LineSegment3d(default, new(1, 0, 0)), new(0, 1, 0));
        var unsupported = new OffsetSurface3d(extrusion, 1);
        await Assert.That(() => unsupported.GetDistanceLowerBound(default, new(0, 0, 1, 1))).Throws<NotSupportedException>();
        await Assert.That(() => extrusion.GetDistanceLowerBound(default, new(-.1, 0, 1, 1))).Throws<ArgumentOutOfRangeException>();
    }
}
