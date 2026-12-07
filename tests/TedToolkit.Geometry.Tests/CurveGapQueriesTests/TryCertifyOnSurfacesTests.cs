namespace TedToolkit.Geometry.Tests.CurveGapQueriesTests;

internal sealed class TryCertifyOnSurfacesTests
{
    private static readonly Vector3d X = new(1, 0, 0);
    private static readonly Vector3d Y = new(0, 1, 0);
    private static readonly Vector3d Z = new(0, 0, 1);
    private static readonly PlanarSurface3d Xy = new(default, X, Y);
    private static readonly PlanarSurface3d Xz = new(default, X, Z);
    private static readonly Bounds2d Box = new(0, 0, 10, 10);

    /// <summary>Compares two plane witnesses and the slack contributed by their finite rectangles.</summary>
    [Test]
    public async Task Should_match_bounded_and_separated_planes()
    {
        var reference = await ReadReference();
        var line = new LineSegment3d(default, new(2, 0, 0));
        var outside = new LineSegment3d(new(9, 0, 0), new(10.001, 0, 0));
        var separated = new PlanarSurface3d(new(0, 0, .001), X, Y);

        await Match(reference, "bounded-planes", line, Xy, Xz, [1e-9], Box, Box);
        await Match(reference, "outside-plane-rect", outside, Xy, Xz, [1e-6, .002], Box, Box);
        await Match(reference, "second-plane-gap", line, Xy, separated, [1e-6, .002], Box, Box);
    }

    /// <summary>Compares entire cone and cylinder sections, including a generator near the apex.</summary>
    [Test]
    public async Task Should_match_full_turn_analytic_supports()
    {
        var reference = await ReadReference();
        var cylinder = new CylinderSurface3d(Frame3d.Identity, 5);
        var cone = new ConeSurface3d(Frame3d.Identity, 2, Math.PI / 6);
        var apex = new ConeSurface3d(Frame3d.Identity, 0, Math.PI / 6);
        var nearTip = new LineSegment3d(new(apex.Slope * 1e-4, 0, 1e-4), new(apex.Slope * 1e-3, 0, 1e-3));
        var crossing = new LineSegment3d(new(-5, 0, 0), new(5, 0, 0));

        await Match(reference, "cylinder-circle", Circle(2, 5), cylinder, Station(2), [1e-9]);
        await Match(reference, "cylinder-off-circle", Circle(2, 5.001), cylinder, Station(2), [1e-6, .002]);
        await Match(reference, "cone-circle", Circle(4, 2 + 4 * cone.Slope), cone, Station(4), [1e-9]);
        await Match(reference, "near-apex", nearTip, apex, Xz, [1e-9]);
        await Match(reference, "axis-crossing", crossing, cylinder, Xz, [1d]);
    }

    /// <summary>Compares witness paths through a rational seam and a spline fold.</summary>
    [Test]
    public async Task Should_match_spline_seams_and_folds()
    {
        var reference = await ReadReference();
        var ring = SurfaceOfRevolution3d.CreateBoundedCylinder(Frame3d.Identity, 5, 4).ToBSplineSurface();
        var arc = new CircularArc3d(Circle(2, 5), -Math.PI / 6, Math.PI / 6);
        var generator = new LineSegment3d(new(5, 0, 1), new(5, 0, 3));
        var cylinder = new CylinderSurface3d(Frame3d.Identity, 5);
        var fold = new BSplineSurface(1, 1, [new(0, 0, 0), new(0, 10, 0), new(5, 0, 0), new(5, 10, 0),
            new(10, 0, 5), new(10, 10, 5)], [0, 0, .5, 1, 1], [0, 0, 1, 1]);

        await Match(reference, "net-seam", arc, ring, Station(2), [1e-6]);
        await Match(reference, "net-line", generator, ring, cylinder, [1e-6]);
        await Match(reference, "fold", FoldEdge(0), fold, fold, [1e-6]);
        await Match(reference, "fold-miss", FoldEdge(.001), fold, fold, [1e-6]);
    }

    /// <summary>Compares a spline isocurve against its support and a normal offset of the support.</summary>
    [Test]
    public async Task Should_match_a_curved_spline_and_its_normal_offset()
    {
        var reference = await ReadReference();
        var bump = new BSplineSurface(2, 2, [new(0, 0, 0), new(0, 4, .9), new(0, 8, 0),
            new(5, 0, 1.2), new(5, 4, 3), new(5, 8, .6), new(10, 0, 0), new(10, 4, 1.5), new(10, 8, .3)],
            [0, 0, 0, 1, 1, 1], [0, 0, 0, 1, 1, 1]);
        var iso = bump.CreateIsoCurveAtU(.5);
        var offset = new OffsetSurface3d(bump, .0001);

        await Match(reference, "curved-net", iso, bump, bump, [1e-6]);
        await Match(reference, "curved-offset", iso, bump, offset, [1e-3, 1e-5]);
    }

    /// <summary>Checks that author-supplied bounds constrain the certificate on skew and radial charts.</summary>
    [Test]
    public async Task Should_keep_witnesses_inside_restricted_charts()
    {
        var skew = new PlanarSurface3d(default, new(2, 0, 0), new(1, 3, 0));
        var line = new LineSegment3d(default, new(21, 0, 0));
        await Assert.That(line.TryCertifyOnSurfaces(skew, Xy, 1e-9, new(0, .5), firstDomain: Box)).IsTrue();
        await Assert.That(line.TryCertifyOnSurfaces(skew, Xy, 1e-9, firstDomain: Box)).IsFalse();
        var cylinder = new CylinderSurface3d(Frame3d.Identity, 5);
        await Assert.That(Circle(2, 5).TryCertifyOnSurfaces(cylinder, Station(2), .002,
            firstDomain: new(0, 0, Math.Tau, 1.999))).IsTrue();
        await Assert.That(Circle(2, 5).TryCertifyOnSurfaces(cylinder, Station(2), .0001,
            firstDomain: new(0, 0, Math.Tau, 1.999))).IsFalse();
        await Assert.That(Circle(2, 5).TryCertifyOnSurfaces(cylinder, Station(2), 1,
            firstDomain: new(0, 0, 1, 3))).IsFalse();
    }

    /// <summary>Certifies a ruling within the requested cone sector in either direction and on a lifted turn.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_certify_a_ruling_inside_a_bounded_cone(bool reversed)
    {
        var cone = new ConeSurface3d(Frame3d.Identity, 2, Math.PI / 6);
        var first = cone.Evaluate(0, .5);
        var last = cone.Evaluate(0, 2.5);
        var line = reversed ? new LineSegment3d(last, first) : new LineSegment3d(first, last);
        var spline = new BSplineCurve(1, [line.Start, line.End], [0, 0, 1, 1], [1, 2]);
        var sector = new Bounds2d(-Math.PI / 6, 0, Math.PI / 6, 3);
        var lifted = new Bounds2d(Math.Tau - .2, 0, Math.Tau + .2, 3);

        await Assert.That(line.TryCertifyOnSurfaces(cone, Xz, 1e-9, firstDomain: sector)).IsTrue();
        await Assert.That(spline.TryCertifyOnSurfaces(cone, Xz, 1e-9, firstDomain: lifted)).IsTrue();
    }

    /// <summary>Refuses out-of-chart rulings, radial separation, apex crossings and unsupported circular arcs.</summary>
    [Test]
    public async Task Should_refuse_an_unproved_ruling_on_a_bounded_cone()
    {
        var cone = new ConeSurface3d(Frame3d.Identity, 2, Math.PI / 6);
        var first = cone.Evaluate(0, .5);
        var last = cone.Evaluate(0, 2.5);
        var line = new LineSegment3d(first, last);
        var lifted = new LineSegment3d(first.Along(X, .001), last.Along(X, .001));
        var throughApex = new ConeSurface3d(Frame3d.Identity, 0, Math.PI / 6);
        var crossing = new LineSegment3d(throughApex.Evaluate(0, -1), throughApex.Evaluate(0, 1));
        var arc = new CircularArc3d(Circle(1, cone.RadiusAtOrigin + cone.Slope), -.1, .2);
        var sector = new Bounds2d(-Math.PI / 6, 0, Math.PI / 6, 3);

        await Assert.That(line.TryCertifyOnSurfaces(cone, Xz, 1e-9,
            firstDomain: new(Math.PI / 6, 0, Math.PI / 2, 3))).IsFalse();
        await Assert.That(line.TryCertifyOnSurfaces(cone, Xz, 1e-9,
            firstDomain: new(-Math.PI / 6, 1, Math.PI / 6, 2))).IsFalse();
        await Assert.That(line.TryCertifyOnSurfaces(cone, Xz, 1e-9,
            interval: new(.3, .7), firstDomain: new(-Math.PI / 6, 1, Math.PI / 6, 2))).IsTrue();
        await Assert.That(lifted.TryCertifyOnSurfaces(cone, Xz, 1e-6, firstDomain: sector)).IsFalse();
        await Assert.That(crossing.TryCertifyOnSurfaces(throughApex, Xz, 1e-9,
            firstDomain: new(-Math.PI / 6, -2, Math.PI / 6, 2))).IsFalse();
        await Assert.That(arc.TryCertifyOnSurfaces(cone, Station(1), 1e-9, firstDomain: sector)).IsFalse();
    }

    /// <summary>Refuses a cone ruling when world-coordinate additions can exceed the requested tolerance.</summary>
    [Test]
    public async Task Should_refuse_a_ruling_when_world_rounding_exceeds_tolerance()
    {
        var origin = Math.ScaleB(1, 53) + Math.ScaleB(1, 51);
        await Assert.That(Frame3d.TryCreate(new(origin, 0, 0), new(1, 0, 1), Y, out var frame)).IsTrue();
        var c = frame.XAxis.X;
        var cone = new ConeSurface3d(frame, 2 / c, Math.Atan(1 - 1.2 / c));
        var ruling = new LineSegment3d(cone.Evaluate(0, 0), cone.Evaluate(0, 5d / 3));
        var sector = new Bounds2d(-.01, -.1, .01, 2);

        await Assert.That(ruling.TryCertifyOnSurfaces(cone, cone, 1e-9,
            firstDomain: sector, secondDomain: sector)).IsFalse();
    }

    /// <summary>Refuses a rational ruling whose endpoint weight underflows under the curve evaluator's scaling.</summary>
    [Test]
    public async Task Should_refuse_a_ruling_with_an_unevaluable_weight_ratio()
    {
        var cone = new ConeSurface3d(Frame3d.Identity, 2, Math.PI / 6);
        var spline = new BSplineCurve(1, [cone.Evaluate(0, .5), cone.Evaluate(0, 2.5)],
            [0, 0, 1, 1], [1e-200, 1e200]);
        var sector = new Bounds2d(-Math.PI / 6, 0, Math.PI / 6, 3);

        await Assert.That(() => spline.Evaluate(0)).Throws<ArithmeticException>();
        await Assert.That(spline.TryCertifyOnSurfaces(cone, cone, 1e-9,
            firstDomain: sector, secondDomain: sector)).IsFalse();
    }

    /// <summary>Refuses a spline ruling when world accumulation can overflow before the control-hull clamp.</summary>
    [Test]
    public async Task Should_refuse_a_spline_ruling_whose_world_evaluation_can_overflow()
    {
        await Assert.That(Frame3d.TryCreate(new(double.MaxValue, 0, 0), Y, X, out var frame)).IsTrue();
        var cone = new ConeSurface3d(frame, 2, Math.PI / 6);
        var spline = new BSplineCurve(1, [cone.Evaluate(0, .5), cone.Evaluate(0, 2.5)], [0, 0, 1, 1], [2, 1]);
        var sector = new Bounds2d(-.01, 0, .01, 3);

        await Assert.That(() => spline.Evaluate(.6987)).Throws<ArithmeticException>();
        await Assert.That(spline.TryCertifyOnSurfaces(cone, cone, 1e294,
            firstDomain: sector, secondDomain: sector)).IsFalse();
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadReference() =>
        SolidCoreReference.ReadObservations("curve_on_supports", "TEDTOOLKIT_CURVE_ON_SUPPORTS_REFERENCE");

    private static async Task Match(IReadOnlyDictionary<string, double[]> reference, string name, ICurve3d curve,
        ISurface3d first, ISurface3d second, double[] tolerances, Bounds2d? firstDomain = null, Bounds2d? secondDomain = null)
    {
        var actual = tolerances.Select(tolerance => curve.TryCertifyOnSurfaces(first, second, tolerance,
            firstDomain: firstDomain, secondDomain: secondDomain) ? 1d : 0d).ToArray();
        await Assert.That(actual.Length).IsEqualTo(reference[name].Length).Because(name);
        for (var i = 0; i < actual.Length; i++)
            await Assert.That(actual[i]).IsEqualTo(reference[name][i]).Because($"{name} at tolerance {tolerances[i]}");
    }

    private static Circle3d Circle(double height, double radius) => new(Frame3d.Identity.Translate(new(0, 0, height)), radius);

    private static PlanarSurface3d Station(double height) => new(new(0, 0, height), X, Y);

    private static BSplineCurve FoldEdge(double z) =>
        new(1, [new(1, 3, 0), new(5, 5, z), new(9, 7, 4)], [0, 0, .5, 1, 1]);
}
