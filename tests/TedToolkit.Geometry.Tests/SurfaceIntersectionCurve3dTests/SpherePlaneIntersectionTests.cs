namespace TedToolkit.Geometry.Tests.SurfaceIntersectionCurve3dTests;

internal sealed class SpherePlaneIntersectionTests
{
    private const double Tolerance = 1e-6;
    private static readonly Bounds2d WholeSphere = new(0, -Math.PI / 2, Math.Tau, Math.PI / 2);
    private static readonly Bounds2d WholeSection = new(-10, -10, 10, 10);

    [Test]
    [Arguments("tilted")]
    [Arguments("horizontal")]
    [Arguments("quadrant")]
    [Arguments("twice")]
    [Arguments("away")]
    public async Task Should_match_the_native_clipped_circle_pieces(string fixture)
    {
        var sphere = new SphereSurface3d(Frame3d.Identity, 5);
        var (plane, normal) = fixture switch
        {
            "tilted" => (new PlanarSurface3d(new(-.5, 0, 0), new(-.3, 0, 1), new(0, 1, 0)), new Vector3d(-1, 0, -.3)),
            "twice" => (new PlanarSurface3d(new(1, 0, 0), new(0, 1, 0), new(0, 0, 1)), new Vector3d(1, 0, 0)),
            "away" => (new PlanarSurface3d(new(0, 1, 0), new(0, 0, 1), new(1, 0, 0)), new Vector3d(0, 1, 0)),
            _ => (new PlanarSurface3d(new(0, 0, 2), new(1, 0, 0), new(0, 1, 0)), new Vector3d(0, 0, 1)),
        };
        var domain = fixture == "quadrant" ? new Bounds2d(0, 0, 10, 10) : WholeSection;
        var intersection = SurfaceIntersections.IntersectSpherePlane(sphere, WholeSphere, plane, domain, Tolerance);
        var native = await SolidCoreReference.ReadObservations("surface_sections", "TEDTOOLKIT_SURFACE_SECTIONS_SOLIDCORE_REFERENCE");
        var pieces = intersection.Arcs.ToArray();
        await Assert.That(pieces.Length).IsEqualTo((int)native[fixture].Single());
        await Assert.That(intersection.Points.Length).IsEqualTo(0);

        var radius = Math.Sqrt(25 - Math.Pow(plane.Origin.OffsetFrom(default).Dot(normal) / normal.Length, 2));
        await Close(pieces.Sum(piece => piece.Curve.GetArcLength(relativeTolerance: 1e-10)),
            (fixture == "quadrant" ? Math.PI / 2 : Math.Tau) * radius, 2e-9);
        var available = pieces.ToList();
        for (var i = 0; i < pieces.Length; i++)
        {
            var values = native[$"{fixture}-{i}"];
            await Assert.That(values[0]).IsLessThanOrEqualTo(Tolerance);
            var nativeStart = ReadPoint(values, 1);
            var nativeEnd = ReadPoint(values, values.Length - 7);
            var piece = available.MinBy(candidate => EndGap(candidate.Curve, nativeStart, nativeEnd))!;
            available.Remove(piece);
            await Close(EndGap(piece.Curve, nativeStart, nativeEnd), 0, 5e-10);
            for (var j = 1; j < values.Length; j += 7)
            {
                var point = ReadPoint(values, j);
                var match = piece.Curve.SolvePoint(point, new(SingleResult: true)).Single();
                await Close(match.Distance, 0, 2e-9);
            }
            await CheckLifts(intersection.Sphere, plane, domain, piece);
        }
    }

    [Test]
    public async Task Should_keep_a_shifted_seam_and_the_callers_skew_plane_coordinates()
    {
        const double seam = .35;
        var origin = new Point3d(17, -9, 4);
        var sphere = new SphereSurface3d(Frame3d.Identity.Translate(origin.OffsetFrom(default)), 5);
        var plane = new PlanarSurface3d(origin.Along(new(0, 0, 1), 2), new(2, 0, 0), new(1, 3, 0));
        var domain = new Bounds2d(seam, -Math.PI / 2, seam + Math.Tau, Math.PI / 2);
        var intersection = SurfaceIntersections.IntersectSpherePlane(sphere, domain, plane, WholeSection);
        var arc = intersection.Arcs.ToArray().Single();
        var radius = Math.Sqrt(21);
        var expected = origin.Along(new(radius * Math.Cos(seam), radius * Math.Sin(seam), 2), 1);
        await Close(EndGap(arc.Curve, expected, expected), 0, 1e-10);
        await CheckLifts(intersection.Sphere, plane, WholeSection, arc);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_split_at_each_pole_and_keep_the_incoming_meridian_parameters(bool followsSeam)
    {
        var sphere = new SphereSurface3d(Frame3d.Identity, 5);
        var plane = new PlanarSurface3d(default, followsSeam ? new(1, 0, 0) : new(0, 1, 0), new(0, 0, 1));
        var intersection = SurfaceIntersections.IntersectSpherePlane(sphere, WholeSphere, plane, WholeSection);
        var pieces = intersection.Arcs.ToArray();
        await Assert.That(pieces.Length).IsEqualTo(2);
        foreach (var piece in pieces)
        {
            await Close(piece.Curve.GetArcLength(), 5 * Math.PI, 1e-9);
            var start = piece.SphereParameters.Evaluate(piece.SphereParameters.DomainStart);
            var end = piece.SphereParameters.Evaluate(piece.SphereParameters.DomainEnd);
            await Close(start.X, end.X, 1e-12);
            await Close(Math.Abs(end.Y - start.Y), 2, 1e-12);
            await CheckLifts(intersection.Sphere, plane, WholeSection, piece);
        }
    }

    [Test]
    public async Task Should_clip_one_piece_against_both_rectangles()
    {
        var sphere = new SphereSurface3d(Frame3d.Identity, 5);
        var plane = new PlanarSurface3d(new(0, 0, 2), new(1, 0, 0), new(0, 1, 0));
        var radius = Math.Sqrt(21);
        var diagonal = radius / Math.Sqrt(2);
        var bounds = new Bounds2d(-10, -10, diagonal, 10);
        var patch = new Bounds2d(0, -.5, Math.PI / 2, .9);
        var intersection = SurfaceIntersections.IntersectSpherePlane(sphere, patch, plane, bounds);
        var arc = intersection.Arcs.ToArray().Single();
        await Close(EndGap(arc.Curve, new(diagonal, diagonal, 2), new(0, radius, 2)), 0, 1e-10);
        await Close(arc.Curve.GetArcLength(), radius * Math.PI / 4, 1e-9);
        await CheckLifts(intersection.Sphere, plane, bounds, arc);
    }

    [Test]
    public async Task Should_find_both_circle_components_at_the_latitude_limits()
    {
        var sphere = new SphereSurface3d(Frame3d.Identity, 5);
        var plane = new PlanarSurface3d(new(1, 0, 0), new(0, 1, 0), new(0, 0, 1));
        var patch = new Bounds2d(0, .2, Math.Tau, .4);
        var intersection = SurfaceIntersections.IntersectSpherePlane(sphere, patch, plane, WholeSection);
        var arcs = intersection.Arcs.ToArray();
        await Assert.That(arcs.Length).IsEqualTo(2);
        var radius = Math.Sqrt(24);
        var z0 = 5 * Math.Sin(.2);
        var z1 = 5 * Math.Sin(.4);
        var length = radius * (Math.Asin(z1 / radius) - Math.Asin(z0 / radius));
        foreach (var arc in arcs)
        {
            var z = new[] { arc.Curve.Evaluate(arc.Curve.DomainStart).Z, arc.Curve.Evaluate(arc.Curve.DomainEnd).Z };
            await Close(z.Min(), z0, 1e-10);
            await Close(z.Max(), z1, 1e-10);
            await Close(arc.Curve.GetArcLength(), length, 1e-9);
            await CheckLifts(intersection.Sphere, plane, WholeSection, arc);
        }
    }

    [Test]
    public async Task Should_keep_an_isolated_contact_with_the_rectangle_edge()
    {
        var sphere = new SphereSurface3d(Frame3d.Identity, 5);
        var plane = new PlanarSurface3d(new(0, 0, 2), new(1, 0, 0), new(0, 1, 0));
        var radius = Math.Sqrt(21);
        var intersection = SurfaceIntersections.IntersectSpherePlane(sphere, WholeSphere, plane, new(radius, -2, 10, 2));
        await Assert.That(intersection.Arcs.Length).IsEqualTo(0);
        var point = intersection.Points.ToArray().Single();
        await Close(point.Point.OffsetFrom(new(radius, 0, 2)).Length, 0, 1e-12);
    }

    [Test]
    public async Task Should_return_only_the_bounded_tangency_point()
    {
        var sphere = new SphereSurface3d(Frame3d.Identity, 5);
        var tangent = new PlanarSurface3d(new(0, 0, 5), new(1, 0, 0), new(0, 1, 0));
        var intersection = SurfaceIntersections.IntersectSpherePlane(sphere, WholeSphere, tangent, WholeSection);
        await Assert.That(intersection.Arcs.Length).IsEqualTo(0);
        var point = intersection.Points.ToArray().Single();
        await Assert.That(point.Point).IsEqualTo(new Point3d(0, 0, 5));
        var uv = point.FirstParameters;
        await Close(intersection.Sphere.Spline.Evaluate(uv.X, uv.Y).OffsetFrom(point.Point).Length, 0, 1e-12);
        var outside = SurfaceIntersections.IntersectSpherePlane(sphere, WholeSphere, tangent, new(1, 1, 2, 2));
        await Assert.That(outside.Arcs.Length + outside.Points.Length).IsEqualTo(0);
    }

    private static async Task CheckLifts(SurfaceSplineForm sphere, PlanarSurface3d plane, Bounds2d planeDomain,
        SpherePlaneIntersectionArc arc)
    {
        await Assert.That(arc.LiftDeviationBound).IsLessThanOrEqualTo(Tolerance);
        var domain = new ParameterInterval(arc.Curve.DomainStart, arc.Curve.DomainEnd);
        await Assert.That(new ParameterInterval(arc.SphereParameters.DomainStart, arc.SphereParameters.DomainEnd)).IsEqualTo(domain);
        await Assert.That(new ParameterInterval(arc.PlaneParameters.DomainStart, arc.PlaneParameters.DomainEnd)).IsEqualTo(domain);
        const double margin = 1e-11;
        for (var i = 0; i <= 200; i++)
        {
            var parameter = domain.Evaluate(i / 200d);
            var point = arc.Curve.Evaluate(parameter);
            var uv = arc.SphereParameters.Evaluate(parameter);
            var pv = arc.PlaneParameters.Evaluate(parameter);
            await Close(uv.OffsetFrom(Clamp(sphere.ModeledDomain, uv)).Length, 0, margin);
            await Close(pv.OffsetFrom(Clamp(planeDomain, pv)).Length, 0, margin);
            await Close(sphere.Spline.Evaluate(uv.X, uv.Y).OffsetFrom(point).Length, 0, arc.LiftDeviationBound + margin);
            await Close(plane.Evaluate(pv.X, pv.Y).OffsetFrom(point).Length, 0, arc.LiftDeviationBound + margin);
        }
    }

    private static Point3d Clamp(Bounds2d domain, Point3d point) => new(domain.U.Clamp(point.X), domain.V.Clamp(point.Y), 0);

    private static double EndGap(BSplineCurve curve, Point3d start, Point3d end)
    {
        var a = curve.Evaluate(curve.DomainStart);
        var b = curve.Evaluate(curve.DomainEnd);
        return Math.Min(a.OffsetFrom(start).Length + b.OffsetFrom(end).Length,
            a.OffsetFrom(end).Length + b.OffsetFrom(start).Length);
    }

    private static Point3d ReadPoint(double[] values, int index) => new(values[index], values[index + 1], values[index + 2]);

    private static async Task Close(double actual, double expected, double tolerance) =>
        await Assert.That(Math.Abs(actual - expected)).IsLessThanOrEqualTo(tolerance);
}
