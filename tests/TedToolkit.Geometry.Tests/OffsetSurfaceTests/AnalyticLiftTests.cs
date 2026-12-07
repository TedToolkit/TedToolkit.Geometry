namespace TedToolkit.Geometry.Tests.OffsetSurfaceTests;

internal sealed class AnalyticLiftTests
{
    [Test]
    [Arguments("cylinder")]
    [Arguments("cone")]
    [Arguments("sphere")]
    [Arguments("torus")]
    public async Task Should_certify_a_circular_lift_in_the_radial_basis_chart(string kind)
    {
        var offset = Offset(kind);
        const double u0 = .2;
        const double u1 = 1.1;
        const double v = .6;
        var middle = offset.Evaluate(0, v);
        var circle = new Circle3d(Frame3d.Identity.Translate(new(0, 0, middle.Z)), middle.X);
        var arc = new CircularArc3d(circle, u0, u1);
        var uv = new BSplineCurve2d(1, [new(u0, v), new(u1, v)], [u0, u0, u1, u1]);
        await Assert.That(offset.TryCertifyLift(uv, arc, new(u0, u1), 1e-7, out var error)).IsTrue();
        await Assert.That(error).IsLessThanOrEqualTo(1e-7);
        var wrong = new CircularArc3d(new Circle3d(circle.Frame, circle.Radius + .001), u0, u1);
        await Assert.That(offset.TryCertifyLift(uv, wrong, new(u0, u1), 1e-7, out _)).IsFalse();
    }

    [Test]
    [Arguments("cylinder")]
    [Arguments("cone")]
    [Arguments("sphere")]
    [Arguments("torus")]
    public async Task Should_enclose_analytic_offset_jets_in_the_original_uv_units(string kind)
    {
        var native = await ReadNative();
        var row = native[kind];
        IntervalTaylor t = (RoundedInterval)row[0];
        t[1] = 1;
        var uv = new IntervalTaylorVector((RoundedInterval).4 + t * .7, (RoundedInterval).55 - t * .22, default);
        var box = OffsetSurfaceBox.Create(Offset(kind), default)!;
        await Assert.That(box.TryRead(uv, out var value, out var single, out var clamped, out _)).IsTrue();
        await Assert.That(single).IsTrue();
        await Assert.That(clamped).IsFalse();
        await Matches(value.Read(0), row, 1, 2e-10);
        await Matches(value.Read(1), row, 4, 1e-8);
        await Matches(value.Read(2) * 2, row, 7, 1e-7);
    }

    [Test]
    [Arguments("circle")]
    [Arguments("circular-arc")]
    [Arguments("ellipse")]
    [Arguments("elliptical-arc")]
    [Arguments("parabola")]
    [Arguments("hyperbola")]
    public async Task Should_keep_the_authored_conic_parameters_in_offset_lifts(string kind)
    {
        var native = await ReadNative();
        var row = native[kind];
        var conic = CreateConic(kind, Frame3d.Identity);
        var domain = new ParameterInterval(conic.DomainStart, conic.DomainEnd);
        var spans = CurveTaylorSpan.ReadLiftCurve(conic, domain, default);
        await Assert.That(spans.Single().TryRead(row[0], row[0], out var jet)).IsTrue();
        await Matches(jet.Read(0), row, 1, 2e-12);
        await Matches(jet.Read(1), row, 4, 2e-12);
        await Matches(jet.Read(2) * 2, row, 7, 2e-12);

        var uv = new ConicCurve2d(conic);
        var projected = uv.EvaluateWithDerivative(row[0]);
        await Assert.That(projected.Point.X).IsEqualTo(row[1]).Within(2e-12);
        await Assert.That(projected.Derivative.Y).IsEqualTo(row[5]).Within(2e-12);
        if (kind is "circle" or "ellipse")
            domain = new(.15, .81);
        var translated = CreateConic(kind, Frame3d.Identity.Translate(new(0, 0, -.3)));
        var plane = new OffsetSurface3d(new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0)), -.3);
        await Assert.That(plane.TryCertifyLift(uv, translated, domain, 1e-7, out var error)).IsTrue();
        await Assert.That(error).IsLessThanOrEqualTo(1e-7);
    }

    [Test]
    public async Task Should_certify_unbounded_lines_in_their_original_parameters()
    {
        var native = await ReadNative();
        var uv = new Line2d(new(1.5, -1), new(-.5, 2));
        var curve = new Line3d(new(1.5, -1, .25), new(-.5, 2, 0));
        var domain = new ParameterInterval(-1.25, 1.5);
        var uvSpan = CurveTaylorSpan.ReadLiftParameters(uv, domain).Single();
        var spatialSpan = CurveTaylorSpan.ReadLiftCurve(curve, domain, default).Single();
        await CompareLine(uvSpan, native["uv-line"]);
        await CompareLine(spatialSpan, native["spatial-line"]);

        var plane = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        var offset = new OffsetSurface3d(plane, .25);
        await Assert.That(offset.TryCertifyLift(uv, curve, domain, 1e-11, out var error)).IsTrue();
        await Assert.That(error).IsLessThanOrEqualTo(1e-11);

        static async Task CompareLine(CurveTaylorSpan span, double[] row)
        {
            await Assert.That(span.TryRead(row[0], row[0], out var jet)).IsTrue();
            await Matches(jet.Read(0), row, 1, 2e-12);
            await Matches(jet.Read(1), row, 4, 2e-12);
            await Matches(jet.Read(2) * 2, row, 7, 2e-12);
        }
    }

    [Test]
    public async Task Should_include_the_polar_ellipse_endpoints_in_a_reversed_lift()
    {
        const double distance = .2;
        var planar = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        var source = EllipticalArc3d.FromPolarAngles(new(Frame3d.Identity, 3, .8), .93, -1.44);
        var target = EllipticalArc3d.FromPolarAngles(new(Frame3d.Identity.Translate(new(0, 0, distance)), 3, .8), .93, -1.44);
        var offset = new OffsetSurface3d(planar, distance);
        var uv = new ConicCurve2d(source);
        await Assert.That(offset.TryCertifyLift(uv, target, new(0, 1), 1e-7, out var error)).IsTrue();
        var end = uv.Evaluate(1);
        await Assert.That(error).IsGreaterThanOrEqualTo(offset.Evaluate(end.X, end.Y).OffsetFrom(target.Evaluate(1)).Length);
    }

    [Test]
    public async Task Should_preserve_the_cone_normal_on_the_negative_nappe()
    {
        var cone = new ConeSurface3d(Frame3d.Identity, 1.25, Math.Atan(.4));
        const double start = .1;
        const double end = .75;
        const double v = -4;
        var offset = new OffsetSurface3d(cone, .2);
        var vertex = offset.Evaluate(0, v);
        await Assert.That(Frame3d.TryCreate(new(0, 0, vertex.Z), new(-1, 0, 0), new(0, -1, 0), out var plane)).IsTrue();
        var arc = new CircularArc3d(new(plane, -vertex.X), start, end);
        var uv = new BSplineCurve2d(1, [new(start, v), new(end, v)], [start, start, end, end]);
        await Assert.That(offset.TryCertifyLift(uv, arc, new(start, end), 1e-7, out _)).IsTrue();
        var point = offset.Evaluate(.37, v);
        await Assert.That(point.OffsetFrom(arc.Circle.Evaluate(.37)).Length).IsLessThan(1e-12);
    }

    private static OffsetSurface3d Offset(string kind) => kind switch
    {
        "cylinder" => new(new CylinderSurface3d(Frame3d.Identity, 2), .2),
        "cone" => new(new ConeSurface3d(Frame3d.Identity, 1.25, Math.Atan(.4)), .2),
        "sphere" => new(new SphereSurface3d(Frame3d.Identity, 2.5), .2),
        "torus" => new(new TorusSurface3d(Frame3d.Identity, 3, .7, .31), -.15),
        _ => throw new ArgumentOutOfRangeException(nameof(kind)),
    };

    private static ICurve3d CreateConic(string kind, Frame3d frame) => kind switch
    {
        "circle" => new Circle3d(frame, 2.4),
        "circular-arc" => new CircularArc3d(new(frame, 2.4), .2, 1.1),
        "ellipse" => new Ellipse3d(frame, 2.2, 1.1),
        "elliptical-arc" => new EllipticalArc3d(new(frame, 2.2, 1.1), .6, -1.1),
        "parabola" => new Parabola3d(frame, .75, new ParameterInterval(-.6, .9)),
        "hyperbola" => new Hyperbola3d(frame, 1.3, .65, new ParameterInterval(-.6, .9)),
        _ => throw new ArgumentOutOfRangeException(nameof(kind)),
    };

    private static async Task Matches(PlanarBlendSpine.EnclosedVector jet, double[] row, int start, double slack)
    {
        var components = new[] { jet.X, jet.Y, jet.Z };
        for (var i = 0; i < components.Length; i++)
        {
            await Assert.That(components[i].Low).IsEqualTo(row[start + i]).Within(slack);
            await Assert.That(components[i].High).IsEqualTo(row[start + i]).Within(slack);
        }
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("analytic_offset_lifts", "TEDTOOLKIT_ANALYTIC_OFFSET_LIFTS_REFERENCE");
}
