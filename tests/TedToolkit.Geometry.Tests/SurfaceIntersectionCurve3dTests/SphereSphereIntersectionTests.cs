namespace TedToolkit.Geometry.Tests.SurfaceIntersectionCurve3dTests;

internal sealed class SphereSphereIntersectionTests
{
    private const double Tolerance = 1e-6;
    private static readonly Bounds2d WholeSphere = new(0, -Math.PI / 2, Math.Tau, Math.PI / 2);

    [Test]
    [Arguments("aligned")]
    [Arguments("shifted")]
    [Arguments("off-axis")]
    [Arguments("window")]
    public async Task Should_match_the_native_pieces_clipped_in_both_sphere_charts(string fixture)
    {
        var first = new SphereSurface3d(Frame3d.Identity, 5);
        var center = fixture == "off-axis" ? new Point3d(3, 2, 1) : new Point3d(0, 0, 6);
        var x = fixture == "aligned" ? new Vector3d(1, 0, 0) : new Vector3d(0, 1, 0);
        var y = fixture switch
        {
            "off-axis" => new Vector3d(0, 0, 1),
            "aligned" => new Vector3d(0, 1, 0),
            _ => new Vector3d(-1, 0, 0),
        };
        await Assert.That(Frame3d.TryCreate(center, x, y, out var frame)).IsTrue();
        var second = new SphereSurface3d(frame, fixture == "off-axis" ? 4 : 5);
        var lastLongitude = ConicSplineForm.AngleAtParameter(4 * .55);
        var window = new Bounds2d(0, ConicSplineForm.AngleAtParameter(.2), lastLongitude, ConicSplineForm.AngleAtParameter(.9));
        var result = SurfaceIntersections.IntersectSpheres(first, fixture == "window" ? window : WholeSphere, second, WholeSphere);
        var native = await SolidCoreReference.ReadObservations("surface_sections", "TEDTOOLKIT_SURFACE_SECTIONS_SOLIDCORE_REFERENCE");
        var pieces = result.Arcs.ToArray();
        await Assert.That(pieces.Length).IsEqualTo((int)native[fixture].Single());
        await Assert.That(result.Points.Length).IsEqualTo(0);
        await Assert.That(result.SupportingSpheresCoincident).IsFalse();

        var distance = center.OffsetFrom(default).Length;
        var station = (distance * distance + first.Radius * first.Radius - second.Radius * second.Radius) / (2 * distance);
        var radius = Math.Sqrt(first.Radius * first.Radius - station * station);
        await Close(pieces.Sum(piece => piece.Curve.GetArcLength(relativeTolerance: 1e-10)),
            radius * (fixture == "window" ? lastLongitude : Math.Tau), 2e-9);
        var available = pieces.ToList();
        for (var i = 0; i < pieces.Length; i++)
        {
            var values = native[$"{fixture}-{i}"];
            await Assert.That(values[0]).IsLessThanOrEqualTo(Tolerance);
            var start = ReadPoint(values, 1);
            var middle = ReadPoint(values, 1 + 3 * 7);
            var end = ReadPoint(values, values.Length - 7);
            var piece = available.MinBy(candidate => EndGap(candidate.Curve, start, end) +
                candidate.Curve.SolvePoint(middle, new(SingleResult: true)).Single().Distance)!;
            available.Remove(piece);
            await Close(EndGap(piece.Curve, start, end), 0, 2e-9);
            for (var j = 1; j < values.Length; j += 7)
            {
                var witness = piece.Curve.SolvePoint(ReadPoint(values, j), new(SingleResult: true)).Single();
                await Close(witness.Distance, 0, 2e-9);
            }
            await CheckLifts(result, piece, first, second);
        }
    }

    [Test]
    public async Task Should_intersect_two_partial_longitude_windows()
    {
        var first = new SphereSurface3d(Frame3d.Identity, 5);
        await Assert.That(Frame3d.TryCreate(new(0, 0, 6), new(0, 1, 0), new(-1, 0, 0), out var frame)).IsTrue();
        var second = new SphereSurface3d(frame, 5);
        var firstWindow = new Bounds2d(0, 0, 1.7, Math.PI / 2);
        var secondWindow = new Bounds2d(-Math.PI / 3, -Math.PI / 2, Math.PI / 3, 0);
        var result = SurfaceIntersections.IntersectSpheres(first, firstWindow, second, secondWindow);
        var piece = result.Arcs.ToArray().Single();
        await Close(EndGap(piece.Curve, At(Math.PI / 6), At(1.7)), 0, 1e-10);
        await Close(piece.Curve.GetArcLength(), 4 * (1.7 - Math.PI / 6), 1e-9);
        await CheckLifts(result, piece, first, second);

        static Point3d At(double angle) => new(4 * Math.Cos(angle), 4 * Math.Sin(angle), 3);
    }

    [Test]
    [Arguments("1e-3", 1e-3)]
    [Arguments("1e-4", 1e-4)]
    [Arguments("1e-5", 1e-5)]
    [Arguments("1e-7", 1e-7)]
    public async Task Should_collapse_a_small_section_only_when_its_radius_fits_the_tolerance(string label, double radius)
    {
        var centerHeight = Math.Sqrt(1 - radius * radius);
        var origin = new SphereSurface3d(Frame3d.Identity, 1);
        var other = new SphereSurface3d(Frame3d.Identity.Translate(new(0, 0, 2 * centerHeight)), 1);
        var lifted = new SphereSurface3d(Frame3d.Identity.Translate(new(0, 0, centerHeight)), 1);
        var plane = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        var pair = SurfaceIntersections.IntersectSpheres(origin, WholeSphere, other, WholeSphere);
        var flat = SurfaceIntersections.IntersectSpherePlane(lifted, WholeSphere, plane, new(-2, -2, 2, 2));
        var native = await SolidCoreReference.ReadObservations("surface_sections", "TEDTOOLKIT_SURFACE_SECTIONS_SOLIDCORE_REFERENCE");
        var nativePair = native[$"tiny-spheres-{label}"];
        var nativePlane = native[$"tiny-plane-{label}"];
        await Assert.That(pair.Points.Length).IsEqualTo((int)nativePair[0]);
        await Assert.That(flat.Points.Length).IsEqualTo((int)nativePlane[0]);
        if (nativePair[0] != 0)
        {
            await Assert.That(pair.Arcs.Length + flat.Arcs.Length).IsEqualTo(0);
            var sample = pair.Points.ToArray().Single();
            await CheckPointLift(pair.FirstSphere, sample.FirstParameters, sample.Point);
            await CheckPointLift(pair.SecondSphere, sample.SecondParameters, sample.Point);
            var planePoint = flat.Points.ToArray().Single();
            await CheckPointLift(flat.Sphere, planePoint.FirstParameters, planePoint.Point);
            return;
        }
        var piece = pair.Arcs.ToArray().Single();
        var planeCircle = flat.Arcs.ToArray().Single();
        await Close(ReadRadius(piece.Curve), nativePair[1], radius * 1e-3);
        await Close(ReadRadius(planeCircle.Curve), nativePlane[1], radius * 1e-3);
        await CheckLifts(pair, piece, origin, other);

        static double ReadRadius(BSplineCurve curve)
        {
            var point = curve.Evaluate(curve.DomainStart);
            return double.Hypot(point.X, point.Y);
        }
    }

    [Test]
    [Arguments(5, 3, 8, 5)]
    [Arguments(5, 3, 2, 5)]
    [Arguments(3, 5, 2, -3)]
    [Arguments(5, 3, 8.0000004, 5)]
    public async Task Should_report_limiting_points_for_external_and_internal_contacts(
        double firstRadius, double secondRadius, double distance, double expectedX)
    {
        var first = new SphereSurface3d(Frame3d.Identity, firstRadius);
        var second = new SphereSurface3d(Frame3d.Identity.Translate(new(distance, 0, 0)), secondRadius);
        var result = SurfaceIntersections.IntersectSpheres(first, WholeSphere, second, WholeSphere);
        await Assert.That(result.Arcs.Length).IsEqualTo(0);
        var sample = result.Points.ToArray().Single();
        await Close(sample.Point.OffsetFrom(new(expectedX, 0, 0)).Length, 0, 1e-12);
        await CheckPointLift(result.FirstSphere, sample.FirstParameters, sample.Point);
        await CheckPointLift(result.SecondSphere, sample.SecondParameters, sample.Point);
        var clipped = SurfaceIntersections.IntersectSpheres(first, new(0, .1, Math.Tau, 1), second, WholeSphere);
        await Assert.That(clipped.Arcs.Length + clipped.Points.Length).IsEqualTo(0);
    }

    [Test]
    [Arguments(5, 0, true)]
    [Arguments(3, 0, false)]
    [Arguments(3, 1, false)]
    [Arguments(3, 9, false)]
    public async Task Should_distinguish_coincident_supports_from_disjoint_spheres(double radius, double distance, bool coincident)
    {
        var first = new SphereSurface3d(Frame3d.Identity, 5);
        var second = new SphereSurface3d(Frame3d.Identity.Translate(new(distance, 0, 0)), radius);
        var result = SurfaceIntersections.IntersectSpheres(first, WholeSphere, second, WholeSphere);
        await Assert.That(result.SupportingSpheresCoincident).IsEqualTo(coincident);
        await Assert.That(result.Arcs.Length + result.Points.Length).IsEqualTo(0);
    }

    private static async Task CheckLifts(SphereSphereIntersection intersection, SphereSphereIntersectionArc arc,
        SphereSurface3d first, SphereSurface3d second)
    {
        await Assert.That(arc.LiftDeviationBound).IsLessThanOrEqualTo(Tolerance);
        var range = new ParameterInterval(arc.Curve.DomainStart, arc.Curve.DomainEnd);
        await Assert.That(new ParameterInterval(arc.FirstParameters.DomainStart, arc.FirstParameters.DomainEnd)).IsEqualTo(range);
        await Assert.That(new ParameterInterval(arc.SecondParameters.DomainStart, arc.SecondParameters.DomainEnd)).IsEqualTo(range);
        for (var i = 0; i <= 200; i++)
        {
            var t = range.Evaluate(i / 200d);
            var point = arc.Curve.Evaluate(t);
            var a = arc.FirstParameters.Evaluate(t);
            var b = arc.SecondParameters.Evaluate(t);
            await Close(point.OffsetFrom(first.Frame.Origin).Length, first.Radius, 2e-10);
            await Close(point.OffsetFrom(second.Frame.Origin).Length, second.Radius, 2e-10);
            await CheckParameterLift(intersection.FirstSphere, a, point, arc.LiftDeviationBound);
            await CheckParameterLift(intersection.SecondSphere, b, point, arc.LiftDeviationBound);
        }
    }

    private static async Task CheckParameterLift(SurfaceSplineForm chart, Point3d uv, Point3d point, double bound)
    {
        var expected = chart.ModeledDomain.Clamp(new Point2d(uv.X, uv.Y));
        await Close(double.Hypot(uv.X - expected.X, uv.Y - expected.Y), 0, 1e-11);
        var on = chart.Spline.Evaluate(expected.X, expected.Y);
        await Close(on.OffsetFrom(point).Length, 0, bound + 1e-11);
    }

    private static async Task CheckPointLift(SurfaceSplineForm chart, Point2d uv, Point3d point) =>
        await CheckParameterLift(chart, new(uv.X, uv.Y, 0), point, Tolerance);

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
