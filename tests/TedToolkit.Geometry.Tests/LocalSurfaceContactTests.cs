namespace TedToolkit.Geometry.Tests;

internal sealed class LocalSurfaceContactTests
{
    private static readonly ParameterInterval Wide = new(-10, 10);

    [Test]
    [Arguments("plane")]
    [Arguments("non-unit")]
    [Arguments("off-window")]
    [Arguments("off-patch")]
    [Arguments("left-root")]
    [Arguments("right-root")]
    [Arguments("near-tangent")]
    [Arguments("near-tangent-skew")]
    [Arguments("tangent-miss")]
    [Arguments("rational")]
    public async Task Should_match_the_native_seeded_tangent_plane_solve(string name)
    {
        var expected = (await Native())[$"line-{name}"];
        var result = SolveLine(name);
        await Assert.That(result.HasValue).IsEqualTo(expected[0] == 1);
        if (result is not { } hit)
            return;
        await Assert.That(hit.LineParameter).IsEqualTo(expected[1]).Within(5e-10);
        await Assert.That(hit.SurfaceParameters.DistanceTo(new(expected[2], expected[3]))).IsLessThan(5e-10);
        await Assert.That(hit.Point.OffsetFrom(new(expected[4], expected[5], expected[6])).Length).IsLessThan(5e-10);
        await Assert.That(hit.Normal.Subtract(new(expected[7], expected[8], expected[9])).Length).IsLessThan(5e-10);
        await Assert.That(hit.Deviation).IsEqualTo(expected[10]).Within(1e-11);
    }

    [Test]
    [Arguments("left", .2, .15, .3)]
    [Arguments("right", .8, .45, .3)]
    [Arguments("no-local-root", .08, .04, .2)]
    [Arguments("near-tangent", .5, .25, .2)]
    [Arguments("near-tangent-skew", .53, .24, .3)]
    [Arguments("line-fallback", .18, .18, .45)]
    public async Task Should_match_the_native_local_curve_solve(string name, double t, double u, double v)
    {
        var expected = (await Native())[$"curve-{name}"];
        var isLine = name == "line-fallback";
        var surface = isLine ? Valley() : Plane();
        ICurve3d curve = isLine ? new Line3d(new(0, .3, .04), new(1, 0, 0)) :
            Parabola(name.StartsWith("near-tangent", StringComparison.Ordinal));
        var interval = isLine ? Wide : name == "no-local-root" ? new(0, .1) : new ParameterInterval(0, 1);
        var result = surface.FindCurveContactNear(curve, t, new(u, v), curveDomain: interval);
        await Assert.That(result.HasValue).IsEqualTo(expected[0] == 1);
        if (result is not { } hit)
            return;
        await Assert.That(hit.CurveParameter).IsEqualTo(expected[1]).Within(1e-9);
        await Assert.That(hit.SurfaceParameters.DistanceTo(new(expected[2], expected[3]))).IsLessThan(1e-9);
        await Assert.That(hit.SurfacePoint.OffsetFrom(new(expected[4], expected[5], expected[6])).Length).IsLessThan(1e-9);
        await Assert.That(hit.Distance).IsEqualTo(expected[7]).Within(1e-11);
        await Assert.That(curve.Evaluate(hit.CurveParameter, hit.CurveSide)).IsEqualTo(hit.CurvePoint);
    }

    [Test]
    public async Task Should_report_a_contact_from_outside_a_seed_span_in_original_line_parameters()
    {
        var surface = Plane();
        var line = new Line3d(new(1, 1.5, -60), new(0, 0, 4));
        var hit = surface.FindLineContactNear(line, new(0, 1), new(-20, 30))!.Value;
        await Assert.That(hit.LineParameter).IsEqualTo(15);
        await Assert.That(hit.SurfaceParameters).IsEqualTo(new(.5, .5));
        await Assert.That(hit.Point).IsEqualTo(line.Evaluate(15));
        await Assert.That(hit.Normal).IsEqualTo(new(0, 0, 6));
        await Assert.That(() => surface.FindLineContactNear(new(default, default), new(0, 1), default))
            .Throws<ArgumentException>();
    }

    private static LocalLineSurfaceContact? SolveLine(string name)
    {
        var up = new Vector3d(0, 0, 1);
        if (name == "rational")
        {
            var rational = Valley(weighted: true);
            var source = rational.Evaluate(.31, .37).Along(up, 1);
            return rational.FindLineContactNear(new(source, up.Scale(-1)), Wide, new(.62, .4), accuracyTolerance: 1e-11);
        }
        if (name is "plane" or "non-unit" or "off-window" or "off-patch")
        {
            var direction = name == "non-unit" ? up.Scale(2) : up;
            var limits = name == "off-window" ? new(0, .5) : Wide;
            Bounds2d? bounds = name == "off-patch" ? new(.1, .1, .4, .9) : null;
            return Plane().FindLineContactNear(new(new(1, 1.5, -2), direction), limits, new(.4, .4),
                surfaceDomain: bounds);
        }
        var (height, seed) = name switch
        {
            "left-root" => (.04, new Point2d(.2, .4)),
            "right-root" => (.04, new Point2d(.8, .4)),
            "near-tangent" => (-1.5e-7, new Point2d(.5, .3)),
            "near-tangent-skew" => (-1.5e-7, new Point2d(.53, .35)),
            _ => (-2e-5, new Point2d(.5, .3)),
        };
        return Valley().FindLineContactNear(new(new(0, .3, height), new(1, 0, 0)), Wide, seed,
            accuracyTolerance: 1e-11);
    }

    private static BSplineSurface Plane() => new(1, 1,
        [default, new(0, 3, 0), new(2, 0, 0), new(2, 3, 0)], [0, 0, 1, 1], [0, 0, 1, 1]);

    private static BSplineSurface Valley(bool weighted = false) => new(2, 1,
        [new(0, 0, .25), new(0, 1, .25), new(.5, 0, -.25), new(.5, 1, -.25), new(1, 0, .25), new(1, 1, .25)],
        [0, 0, 0, 1, 1, 1], [0, 0, 1, 1], weighted ? [1, 1, 1.7, 1.7, 1, 1] : []);

    private static BSplineCurve Parabola(bool near)
    {
        var offset = near ? .04000015 : 0;
        return new(2, [new(0, .6, .21 + offset), new(.5, .6, -.29 + offset), new(1, .6, .21 + offset)], [0, 0, 0, 1, 1, 1]);
    }

    private static Task<IReadOnlyDictionary<string, double[]>> Native() =>
        SolidCoreReference.ReadObservations("local_surface_contacts", "TEDTOOLKIT_LOCAL_SURFACE_CONTACTS_REFERENCE");
}
