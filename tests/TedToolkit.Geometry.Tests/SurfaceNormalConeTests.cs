namespace TedToolkit.Geometry.Tests;

internal sealed class SurfaceNormalConeTests
{
    private static readonly PlanarSurface3d Plane = new(default, new(2, 0, 0), new(1, 3, 0));
    private static readonly SphereSurface3d Sphere = new(Frame3d.Identity.Translate(new(1, 2, 3)), 2);
    private static readonly CylinderSurface3d Cylinder = new(default, 2);
    private static readonly ConeSurface3d Cone = new(default, 2, Math.Atan(-1d / 3));
    private static readonly TorusSurface3d Torus = new(default, 3, 1);

    [Test]
    [Arguments("plane")]
    [Arguments("sphere")]
    [Arguments("cylinder")]
    [Arguments("cone")]
    [Arguments("cone-beyond-apex")]
    [Arguments("torus")]
    [Arguments("torus-inner")]
    [Arguments("step")]
    [Arguments("zero-radius")]
    [Arguments("center")]
    [Arguments("axis")]
    [Arguments("apex-height")]
    [Arguments("horn")]
    [Arguments("wide")]
    [Arguments("invalid")]
    public async Task Should_bound_normal_lines_as_solidcore_does(string name)
    {
        var observations = await Native();
        var expected = observations[name];
        var (surface, center, radius, uv) = Case(name);
        var actual = surface.GetNormalConeInBall(center, radius);
        await Assert.That(actual.HasValue).IsEqualTo(expected[0] == 1);
        if (actual is not { } cone)
            return;

        var axis = new Vector3d(expected[1], expected[2], expected[3]);
        await Assert.That(cone.Axis.Length).IsEqualTo(1).Within(5e-15);
        await Assert.That(cone.Axis.Cross(axis).Length).IsLessThan(5e-15);
        await Assert.That(cone.HalfAngle).IsEqualTo(expected[4]).Within(1e-14);
        if (uv is not { } parameters)
            return;

        var largest = 0d;
        for (var i = -12; i <= 12; i++)
        for (var j = -12; j <= 12; j++)
        {
            var (point, du, dv) = surface.EvaluateWithDerivatives(parameters.X + i * .004, parameters.Y + j * .004);
            if (point.OffsetFrom(center).Length > radius)
                continue;
            var normal = du.Cross(dv);
            var angle = Math.Atan2(cone.Axis.Cross(normal).Length, Math.Abs(cone.Axis.Dot(normal)));
            largest = Math.Max(largest, angle);
        }
        await Assert.That(largest).IsGreaterThan(.2 * cone.HalfAngle);
        await Assert.That(largest).IsLessThanOrEqualTo(cone.HalfAngle);
    }

    [Test]
    public async Task Should_return_no_cone_for_an_unsupported_surface_or_nonfinite_ball()
    {
        var spline = new BSplineSurface(1, 1, [default, new(0, 1, 0), new(1, 0, 0), new(1, 1, 0)],
            [0, 0, 1, 1], [0, 0, 1, 1]);
        await Assert.That(spline.GetNormalConeInBall(default, .1)).IsNull();
        await Assert.That(Plane.GetNormalConeInBall(new(double.NaN, 0, 0), .1)).IsNull();
        await Assert.That(Plane.GetNormalConeInBall(default, double.PositiveInfinity)).IsNull();
    }

    [Test]
    [Arguments("reach-equator", 0d, 1e-5)]
    [Arguments("reach-mid-latitude", .5, 1e-5)]
    [Arguments("reach-high-latitude", .9, 1e-5)]
    [Arguments("reach-narrow-crossing", .999, 1e-5)]
    [Arguments("reach-near-touch", 1 - 1e-9, 1e-5)]
    [Arguments("reach-zero-tolerance", 0d, 0d)]
    public async Task Should_certify_a_surface_crossing_within_the_normal_cones(string name, double height, double tolerance)
    {
        var expected = (await Native())[name];
        var radius = Math.Sqrt(1 - height * height);
        var frame = Frame3d.Identity.Translate(new(0, 0, height));
        var circle = new Circle3d(frame, radius);
        var sectionPlane = new PlanarSurface3d(frame.Origin, new(1, 0, 0), new(0, 1, 0));
        var sphere = new SphereSurface3d(default, 1);
        var reach = SurfaceNormalCones.GetIntersectionCrossingReach(circle, new(0, Math.Tau),
            sectionPlane, sphere, tolerance);
        await Assert.That(reach.HasValue).IsEqualTo(expected[0] == 1);
        if (reach is not { } bound)
            return;
        var analytic = tolerance / radius;
        await Assert.That(bound).IsGreaterThanOrEqualTo(analytic);
        if (height == 0)
            await Assert.That(bound).IsLessThanOrEqualTo(1.001 * analytic);
        await Assert.That(bound).IsEqualTo(expected[1]).Within(5e-12 * analytic);
        var clipped = SurfaceNormalCones.GetIntersectionCrossingReach(circle, new(.4, .8),
            sectionPlane, sphere, tolerance);
        await Assert.That(clipped!.Value).IsGreaterThanOrEqualTo(analytic);
    }

    [Test]
    public async Task Should_certify_perpendicular_planes_and_handle_cancellation_or_unavailable_hulls()
    {
        var expected = await Native();
        var wall = new PlanarSurface3d(default, new(1, 0, 0), new(0, 0, 1));
        var line = new LineSegment3d(default, new(1, 0, 0));
        var interval = new ParameterInterval(0, 1);
        const double tolerance = 1e-5;
        var reach = SurfaceNormalCones.GetIntersectionCrossingReach(line, interval, Plane, wall, tolerance);
        await Assert.That(expected["reach-planes"][0]).IsEqualTo(1);
        await Assert.That(reach!.Value).IsGreaterThanOrEqualTo(tolerance);
        await Assert.That(reach.Value).IsEqualTo(expected["reach-planes"][1]).Within(2e-18);
        await Assert.That(expected["reach-no-hull"][0]).IsEqualTo(0);
        await Assert.That(SurfaceNormalCones.GetIntersectionCrossingReach(new UnsupportedTrace(), interval,
            Plane, wall, tolerance)).IsNull();
        await Assert.That(SurfaceNormalCones.GetIntersectionCrossingReach(line, interval, Plane, Plane, tolerance)).IsNull();
        await Assert.That(() => SurfaceNormalCones.GetIntersectionCrossingReach(line, interval, Plane, wall, tolerance,
            new CancellationToken(true))).Throws<OperationCanceledException>();
    }

    private sealed class UnsupportedTrace : ICurve3d
    {
        public double DomainStart => 0;
        public double DomainEnd => 1;
        public CurveDerivatives3d EvaluateJet(double parameter, SplineKnotSide side) =>
            throw new InvalidOperationException("This trace has no geometry that can be enclosed.");
    }

    private static Task<IReadOnlyDictionary<string, double[]>> Native() =>
        SolidCoreReference.ReadObservations("surface_normal_cone", "TEDTOOLKIT_SURFACE_NORMAL_CONE_REFERENCE");

    private static (ISurface3d Surface, Point3d Center, double Radius, Point2d? Uv) Case(string name) => name switch
    {
        "plane" => (Plane, new(9, -2, 1), 8, null),
        "sphere" => (Sphere, new(3, 2, 3), .1, new(0, 0)),
        "cylinder" => (Cylinder, new(1.2, 1.6, .7), .05, new(Math.Atan2(1.6, 1.2), .7)),
        "cone" => (Cone, new(1.5, 0, 1.5), .05, new(0, 1.5)),
        "cone-beyond-apex" => (Cone, new(1, 0, 9), .05, new(Math.PI, 9)),
        "torus" => (Torus, new(3.6, 0, .8), .05, new(0, Math.Atan2(.8, .6))),
        "torus-inner" => (new ToroidalSurface3d(default, -3, 1), new(2, 0, 0), .05, new(Math.PI, 0)),
        "step" => (Plane, new(0, 0, 1), .1, null),
        "zero-radius" => (Sphere, new(3, 2, 3), 0, null),
        "center" => (Sphere, new(2, 2, 3), 1, null),
        "axis" => (Cylinder, new(0, 0, 1), .1, null),
        "apex-height" => (Cone, new(.1, 0, 5.99), .05, null),
        "horn" => (new ToroidalSurface3d(default, 1, 1), new(2, 0, 0), .05, null),
        "wide" => (Torus, new(3.1, 0, 0), .06, null),
        "invalid" => (Plane, default, -.1, null),
        _ => throw new ArgumentOutOfRangeException(nameof(name)),
    };
}
