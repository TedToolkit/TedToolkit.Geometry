namespace TedToolkit.Geometry.Tests.OffsetSurfaceTests;

internal sealed class SweptLiftTests
{
    private const double Distance = .17;
    private static readonly ParameterInterval Unit = new(0, 1);
    private static readonly Vector3d Translation = new(.2, 1.6, -.25);

    [Test]
    [Arguments("extrusion")]
    [Arguments("revolution-profile-first")]
    [Arguments("revolution-angle-first")]
    [Arguments("revolution-wrapped")]
    public async Task Should_enclose_composed_swept_offset_jets_like_solidcore(string kind)
    {
        var native = await SolidCoreReference.ReadObservations("swept_offset_lifts", "TEDTOOLKIT_SWEPT_OFFSET_LIFTS_REFERENCE");
        var row = native[kind];
        IntervalTaylor t = (RoundedInterval)row[0];
        t[1] = 1;
        var wrapped = kind == "revolution-wrapped";
        var angleFirst = wrapped || kind == "revolution-angle-first";
        var profileParameter = (RoundedInterval)(wrapped ? 1.28 : .28) + t * .41;
        var sweepParameter = (RoundedInterval).34 - t * .27;
        var uv = angleFirst ? new IntervalTaylorVector(sweepParameter, profileParameter, default) :
            new IntervalTaylorVector(profileParameter, sweepParameter, default);
        var placement = new Transform3d(new(3, -2, 5), new(-1.2, .1, 0), new(.25, .8, .2), new(.2, -.1, 1.1));
        ISurface3d basis = kind == "extrusion" ? new LinearExtrusionSurface3d(OpenProfile(), Translation) :
            new PlacedRevolutionSurface3d(wrapped ? ClosedProfile() : OpenProfile(), new(.25, 0, .4), new(0, 0, 1),
                placement, profileParameterFirst: !angleFirst);
        var box = OffsetSurfaceBox.Create(new(basis, Distance), default)!;
        await Assert.That(box.TryRead(uv, out var value, out var single, out var clamped, out _)).IsTrue();
        await Assert.That(single).IsTrue();
        await Assert.That(clamped).IsFalse();
        await Matches(value.Read(0), 1, 2e-10);
        await Matches(value.Read(1), 4, 1e-8);
        await Matches(value.Read(2) * 2, 7, 1e-7);

        async Task Matches(PlanarBlendSpine.EnclosedVector actual, int start, double tolerance)
        {
            var components = new[] { actual.X, actual.Y, actual.Z };
            for (var i = 0; i < components.Length; i++)
            {
                await Assert.That(components[i].Low).IsEqualTo(row[start + i]).Within(tolerance);
                await Assert.That(components[i].High).IsEqualTo(row[start + i]).Within(tolerance);
            }
        }
    }

    [Test]
    [Arguments("line", -.31)]
    [Arguments("parabola", .38)]
    [Arguments("ellipse", 6.7)]
    [Arguments("signed-spline", .37)]
    public async Task Should_certify_exact_extrusion_lifts_from_supported_profiles(string kind, double parameter)
    {
        ICurve3d profile = kind switch
        {
            "line" => new Line3d(new(2, 0, 0), new(.5, 0, 1)),
            "parabola" => new Parabola3d(Frame3d.Identity, .6, new(-1, 1)),
            "ellipse" => new Ellipse3d(Frame3d.Identity, 1.7, .9),
            "signed-spline" => new HomogeneousBSplineCurve(2,
                [new(new(-1.25, 0, 0), -1), new(new(-1.1625, 0, -.3), -.75), new(new(-1.85, 0, -1.2), -1)],
                [0, 0, 0, 1, 1, 1]),
            _ => throw new ArgumentOutOfRangeException(nameof(kind)),
        };
        var offset = new OffsetSurface3d(new LinearExtrusionSurface3d(profile, Translation), Distance);
        const double v0 = -.4;
        const double speed = .83;
        var uv = new Line2d(new(parameter, v0), new(0, speed));
        var start = offset.Evaluate(parameter, v0);
        var exact = new Line3d(start, Translation.Scale(speed));
        await Assert.That(offset.TryCertifyLift(uv, exact, Unit, 1e-8, out var error)).IsTrue();
        await Assert.That(error).IsLessThan(1e-8);
        var displaced = new Line3d(start.Along(new(0, 0, 1), .001), exact.Direction);
        await Assert.That(offset.TryCertifyLift(uv, displaced, Unit, 1e-8, out _)).IsFalse();
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_certify_a_circular_lift_on_a_revolution_in_both_chart_orders(bool profileFirst)
    {
        const double u0 = -.35;
        const double u1 = .73;
        const double parameter = .42;
        var basis = new PlacedRevolutionSurface3d(OpenProfile(), default, new(0, 0, 2), default, profileFirst);
        var offset = new OffsetSurface3d(basis, Distance);
        var start = profileFirst ? offset.Evaluate(parameter, 0) : offset.Evaluate(0, parameter);
        var circle = new Circle3d(Frame3d.Identity.Translate(new(0, 0, start.Z)), start.X);
        var curve = new CircularArc3d(circle, u0, u1);
        var uv = profileFirst ? new Line2d(new(parameter, 0), new(0, 1)) : new Line2d(new(0, parameter), new(1, 0));
        await Assert.That(offset.TryCertifyLift(uv, curve, new(u0, u1), 1e-7, out var error)).IsTrue();
        await Assert.That(error).IsLessThan(1e-7);
    }

    [Test]
    public async Task Should_bound_both_sides_of_a_wrapped_closed_profile_seam()
    {
        var profile = new BSplineCurve(1,
            [new(2, 0, 0), new(3, 0, 1), new(4, 0, 0), new(3, 0, -1), new(2, 0, 0)],
            [0, 0, 1, 2, 3, 4, 4]);
        var basis = new PlacedRevolutionSurface3d(profile, default, new(0, 0, 1), default);
        var offset = new OffsetSurface3d(basis, Distance);
        var uv = new Line2d(new(0, 3.85), new(0, .3));
        var reference = new BSplineCurve(1, [profile.Evaluate(3.85), profile.Evaluate(4), profile.Evaluate(.15)],
            [0, 0, .5, 1, 1]);
        await Assert.That(offset.TryCertifyLift(uv, reference, Unit, Distance + .002, out var error)).IsTrue();
        await Assert.That(error).IsGreaterThanOrEqualTo(Distance - 1e-13);
        await Assert.That(offset.TryCertifyLift(uv, reference, Unit, Distance - .002, out _)).IsFalse();
    }

    [Test]
    public async Task Should_only_lift_a_singular_extrusion_for_zero_offset()
    {
        var basis = new LinearExtrusionSurface3d(new Line3d(new(1, 0, 0), new(0, 2, 0)), new(0, 1, 0));
        var uv = new Line2d(new(0, -.4), new(1, .5));
        var curve = new Line3d(new(1, -.4, 0), new(0, 2.5, 0));
        await Assert.That(new OffsetSurface3d(basis, 0).TryCertifyLift(uv, curve, Unit, 1e-10, out _)).IsTrue();
        await Assert.That(new OffsetSurface3d(basis, Distance).TryCertifyLift(uv, curve, Unit, 1e-10, out _)).IsFalse();
    }

    [Test]
    [Arguments("line")]
    [Arguments("spline")]
    [Arguments("homogeneous")]
    public async Task Should_certify_a_lift_through_both_finite_profile_endpoints(string kind)
    {
        var profile = new LineSegment3d(new(1, 0, 0), new(3, 0, 0));
        var offset = new OffsetSurface3d(new LinearExtrusionSurface3d(profile, new(0, 1, 0)), Distance);
        ICurve2d uv = kind switch
        {
            "line" => new Line2d(new(0, .25), new(1, 0)),
            "spline" => new BSplineCurve2d(1, [new(0, .25), new(1, .25)], [0, 0, 1, 1]),
            "homogeneous" => new HomogeneousBSplineCurve2d(1,
                [new(new(0, -.1875), -.75), new(new(-.75, -.1875), -.75)], [0, 0, 1, 1]),
            _ => throw new ArgumentOutOfRangeException(nameof(kind)),
        };
        var curve = new Line3d(new(1, .25, Distance), new(2, 0, 0));
        await Assert.That(offset.TryCertifyLift(uv, curve, Unit, 1e-9, out _)).IsTrue();
    }

    [Test]
    public async Task Should_refuse_to_lift_outside_an_open_profile()
    {
        var offset = new OffsetSurface3d(new LinearExtrusionSurface3d(OpenProfile(), Translation), Distance);
        var uv = new Line2d(new(-.1, 0), new(.5, 0));
        var curve = new Line3d(default, new(0, 1, 0));
        await Assert.That(offset.TryCertifyLift(uv, curve, Unit, 10, out _)).IsFalse();
    }

    private static BSplineCurve OpenProfile() => new(2,
        [new(1.25, 0, 0), new(1.55, 0, .4), new(1.85, 0, 1.2)], [0, 0, 0, 1, 1, 1]);

    private static BSplineCurve ClosedProfile() => new(3,
        [new(2, 0, 0), new(3, 0, 1), new(4, 0, -.65), new(2, 0, 0)], [0, 0, 0, 0, 1, 1, 1, 1]);
}
