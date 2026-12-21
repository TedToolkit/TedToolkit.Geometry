namespace TedToolkit.Geometry.Tests;

internal sealed class PlanarDomainTrimmingTests
{
    private static readonly PlanarSurface3d Plane = new(default, new(1, 0, 0), new(0, 1, 0));
    private static readonly Bounds2d Rectangle = new(-5, -3, 5, 3);

    [Test]
    [Arguments(0d)]
    [Arguments(-1d)]
    [Arguments(1e-9)]
    public async Task Should_keep_only_the_three_circle_pieces_inside_the_domain(double tolerance)
    {
        // Native surface/plane/p2.rs::zero_tolerance_trim_keeps_only_the_in_domain_arcs (#32305).
        var circle = new Circle3d(Frame3d.Identity, 4);
        var arcs = Plane.TrimCurveToDomain(circle, Rectangle, tolerance);
        var a = Math.Asin(.75);
        ParameterInterval[] expected = [new(0, a), new(Math.PI - a, Math.PI + a), new(Math.Tau - a, Math.Tau)];
        await Assert.That(arcs.Length).IsEqualTo(expected.Length);
        for (var i = 0; i < arcs.Length; i++)
        {
            await Assert.That(arcs[i].Min).IsEqualTo(expected[i].Min).Within(1e-9);
            await Assert.That(arcs[i].Max).IsEqualTo(expected[i].Max).Within(1e-9);
        }
        await CheckRegion(Plane, circle, Rectangle, arcs, 1e-9);
    }

    [Test]
    public async Task Should_clip_to_the_planes_owned_domain_when_the_request_extends_past_it()
    {
        // Native issue_32270_a_trim_past_the_planes_domain_keeps_only_the_stretch_inside_it (gen0099).
        var plane = new PlanarSurface3d(new(-4, -.5294544605043185, 7.5717618940076825),
            new(1.7423625996674648, 0, 0), new Vector3d(0, -.7532335190079053, -.657753195235848).Scale(1.127066941561294));
        var own = new Bounds2d(-3.9215573627500717, 6.090965504666794, 1.6008288487933848, 14.031358999986777);
        var request = new Bounds2d(-4.921557362750072, 6.090965504666794, 2.100828848793385, 14.031358999986777);
        var curve = new BSplineCurve(1,
            [new(-2.7668224029283373, -11.194707213013476, -1.7415571484063044),
                new(-.9664805643209382, -6.9629744784989, 1.9537586564150198),
                new(-.2785182034896212, -12.071663349435132, -2.5073498093234203)],
            [0, 0, .5, 1, 1]);
        var pieces = plane.TrimCurveToDomain(curve, request, 1e-6, own);
        await Assert.That(pieces.Length).IsEqualTo(1);
        await Assert.That(pieces[0].Min).IsEqualTo(0d);
        await Assert.That(pieces[0].Max).IsEqualTo(.43215312896863184).Within(1e-9);
        await CheckRegion(plane, curve, own, pieces, 1e-6);
    }

    [Test]
    public async Task Should_not_duplicate_coincident_ranges_on_a_plane_narrower_than_the_tolerance()
    {
        // Native issue_32270_a_plane_narrower_than_the_tolerance_reports_a_stretch_once (gen0045).
        var plane = new PlanarSurface3d(new(-7.673284185446436, 1, 2.361333337460863),
            new(-.07558446526557686, -.8076566983543954, .5847885482922812),
            new(.9683111759836065, -.1994511698872656, -.15030867338861664));
        var own = new Bounds2d(9.040643442796586, 1, 9.040643443796586, 4.417901219996068);
        var request = new Bounds2d(8.040643442796586, 1, 9.540643443796586, 4.417901219996068);
        var curve = new BSplineCurve(1,
            [new(-2.7699011566722875, -7.452478802139559, 6.780985387333013),
                new(-4.00268792035274, -7.198551378187589, 6.972347985877828),
                new(-4.940740262817355, -7.005332873898697, 7.117959651496452),
                new(-4.236744701117591, -7.150340740014963, 7.008680070429417),
                new(-4.653831587659791, -7.06442985809462, 7.073423490119097),
                new(-3.049650923383421, -7.394856396415257, 6.824410286807627)],
            [0, 0, .2, .4, .6, .8, 1, 1]);
        var pieces = plane.TrimCurveToDomain(curve, request, 1e-6, own);
        await Assert.That(pieces.Length).IsEqualTo(1);
        await CheckRegion(plane, curve, own, pieces, 1e-6);
    }

    [Test]
    public async Task Should_collapse_only_sub_tolerance_analytic_tails_to_source_point_contacts()
    {
        // Native clipped_sub_tolerance_tails_are_point_contacts and clipping_retains_a_curve_at_the_extent_rounding_boundary.
        var line = new LineSegment3d(new(-10, 0, 0), new(-5 + 1e-10, 0, 0));
        await Assert.That(Frame3d.TryCreate(new(-5, 0, 0), new(-1, 0, 0), new(0, 1, 0), out var frame)).IsTrue();
        var arc = new CircularArc3d(new(frame, 2), 0, (90 + 1e-8) * Math.PI / 180);
        foreach (var curve in new ICurve3d[] { line, arc })
        {
            var pieces = Plane.TrimCurveToDomain(curve, Rectangle, 1e-6);
            await Assert.That(pieces.Length).IsEqualTo(1);
            await Assert.That(pieces[0].Length).IsEqualTo(0d);
            await Assert.That(Math.Abs(curve.Evaluate(pieces[0].Min).X + 5)).IsLessThan(1e-6);
        }
        // In the opposite direction the tiny initial interval precedes a boundary solution,
        // and native drops it while retaining the curve-end tail above.
        var reverse = new LineSegment3d(line.End, line.Start);
        await Assert.That(Plane.TrimCurveToDomain(reverse, Rectangle, 1e-8).Length).IsEqualTo(0);

        var fullCircle = new Circle3d(Frame3d.Identity, 2);
        var full = Plane.TrimCurveToDomain(fullCircle, Rectangle, 1e-6);
        await Assert.That(full.Length).IsEqualTo(1);
        await Assert.That(full[0].Length).IsEqualTo(Math.Tau);

        var scaledLine = new Line3d(default, new(1.3, 0, 0));
        var rounded = Plane.TrimCurveToDomain(scaledLine, Rectangle, .91, curveDomain: new(-.3, .4));
        await Assert.That(rounded.Length).IsEqualTo(1);
        await Assert.That(rounded[0].Length).IsEqualTo(.7);
        var diameter = Plane.TrimCurveToDomain(new Circle3d(Frame3d.Identity, .455), Rectangle, .91);
        await Assert.That(diameter.Length).IsEqualTo(1);
        await Assert.That(diameter[0].Length).IsEqualTo(Math.Tau);
    }

    [Test]
    public async Task Should_split_a_vertical_conic_where_its_actual_curve_crosses_the_rectangle_side()
    {
        // All projected points have U = 5. Only two spatial points meet the side line.
        // The first is the source seam; the crossing at pi divides two retained free intervals.
        await Assert.That(Frame3d.TryCreate(new(5, 0, 0), new(0, 1, 0), new(0, 0, 1), out var frame)).IsTrue();
        var circle = new Circle3d(frame, 2);
        var pieces = Plane.TrimCurveToDomain(circle, Rectangle);
        await Assert.That(pieces.Length).IsEqualTo(2);
        await Assert.That(pieces[0].Min).IsEqualTo(0d);
        await Assert.That(pieces[0].Max).IsEqualTo(Math.PI).Within(1e-9);
        await Assert.That(pieces[1].Min).IsEqualTo(Math.PI).Within(1e-9);
        await Assert.That(pieces[1].Max).IsEqualTo(Math.Tau);
        await Assert.That(circle.Evaluate(pieces[0].Max).OffsetFrom(new(5, -2, 0)).Length).IsLessThan(1e-9);
        await CheckRegion(Plane, circle, Rectangle, pieces, 1e-9);
    }

    [Test]
    public async Task Should_retain_curved_spline_and_hyperbola_pieces_in_the_source_clock()
    {
        // A curved quadratic with linear x(t) = -2 + 4*t crosses both vertical sides.
        var spline = new BSplineCurve(2, [new(-2, 0, 0), new(0, 2, 0), new(2, 0, 0)], [0, 0, 0, 1, 1, 1]);
        var rectangle = new Bounds2d(-1, -1, 1, 2);
        var pieces = Plane.TrimCurveToDomain(spline, rectangle, 1e-9);
        await Assert.That(pieces.Length).IsEqualTo(1);
        await Assert.That(pieces[0].Min).IsEqualTo(.25).Within(1e-8);
        await Assert.That(pieces[0].Max).IsEqualTo(.75).Within(1e-8);
        await CheckRegion(Plane, spline, rectangle, pieces, 1e-7);

        // The rational hyperbola carrier has a different interior clock from the authored STEP parameter.
        var hyperbola = new Hyperbola3d(Frame3d.Identity, 1, 1);
        rectangle = new(0, -.5, 3, .5);
        pieces = Plane.TrimCurveToDomain(hyperbola, rectangle, 1e-9);
        await Assert.That(pieces.Length).IsEqualTo(1);
        await Assert.That(pieces[0].Min).IsEqualTo(-Math.Asinh(.5)).Within(1e-8);
        await Assert.That(pieces[0].Max).IsEqualTo(Math.Asinh(.5)).Within(1e-8);
        await CheckRegion(Plane, hyperbola, rectangle, pieces, 1e-7);
    }

    [Test]
    public async Task Should_retain_a_single_crossing_of_a_clamped_degenerate_domain_and_skip_an_ellipse_graze()
    {
        var line = new LineSegment3d(new(-2, 0, 0), new(2, 0, 0));
        var own = new Bounds2d(-1, -1, 1, 1);
        var cuts = Plane.TrimCurveToDomain(line, new(2, -1, 3, 1), 0, own);
        await Assert.That(cuts.Length).IsEqualTo(1);
        await Assert.That(cuts[0]).IsEqualTo(new ParameterInterval(.75));
        await Assert.That(line.Evaluate(cuts[0].Min)).IsEqualTo(new Point3d(1, 0, 0));

        var outside = new Circle3d(Frame3d.Identity.Translate(new(0, 5, 0)), 2);
        await Assert.That(Plane.TrimCurveToDomain(outside, Rectangle).Length).IsEqualTo(0);

        // Reversed fractional ellipse clocks remain in the original evaluator's increasing source interval.
        var clockwise = new EllipticalArc3d(new(Frame3d.Identity, 4, 4), 0, -Math.Tau);
        var pieces = Plane.TrimCurveToDomain(clockwise, Rectangle);
        await Assert.That(pieces.Length).IsEqualTo(3);
        await CheckRegion(Plane, clockwise, Rectangle, pieces, 1e-9);
        await Assert.That(() => Plane.TrimCurveToDomain(line, Rectangle, cancellationToken: new(true)))
            .Throws<OperationCanceledException>();
    }

    private static async Task CheckRegion(PlanarSurface3d plane, ICurve3d curve, Bounds2d region,
        ParameterInterval[] pieces, double slack)
    {
        var previous = curve.DomainStart;
        var minimumDepth = double.PositiveInfinity;
        foreach (var piece in pieces)
        {
            await Assert.That(piece.Min >= previous).IsTrue();
            for (var i = 0; i <= 64; i++)
                minimumDepth = Math.Min(minimumDepth, Depth(curve.Evaluate(piece.Evaluate(i / 64d))));
            previous = piece.Max;
        }
        await Assert.That(minimumDepth).IsGreaterThanOrEqualTo(-slack);
        var domain = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
        var keptEveryInteriorSample = true;
        for (var i = 0; i <= 4096; i++)
        {
            var t = domain.Evaluate(i / 4096d);
            if (Depth(curve.Evaluate(t)) > slack)
                keptEveryInteriorSample &= pieces.Any(piece => piece.Contains(t));
        }
        await Assert.That(keptEveryInteriorSample).IsTrue();

        double Depth(Point3d point)
        {
            var uv = plane.GetParameters(point);
            return Math.Min(Math.Min(uv.X - region.Min.X, region.Max.X - uv.X),
                Math.Min(uv.Y - region.Min.Y, region.Max.Y - uv.Y));
        }
    }
}
