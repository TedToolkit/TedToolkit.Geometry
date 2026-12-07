namespace TedToolkit.Geometry.Tests.SurfaceIntersectionCurve3dTests;

internal sealed class ConePlaneIntersectionTests
{
    private const double Tolerance = 1e-6;
    private static readonly ConeSurface3d Cone = new(Frame3d.Identity, 2, Math.Atan(.25));
    private static readonly Bounds2d WholeCone = new(0, 0, Math.Tau, 12);
    private static readonly Bounds2d LargePlane = new(-20, -20, 20, 20);

    [Test]
    [Arguments("transverse")]
    [Arguments("oblique")]
    [Arguments("oblique-clip")]
    [Arguments("axial")]
    [Arguments("tangent")]
    [Arguments("parabolic")]
    [Arguments("hyperbolic")]
    [Arguments("disjoint")]
    public async Task Should_match_the_native_analytic_and_general_sections(string fixture)
    {
        var plane = fixture switch
        {
            "transverse" => Flat(5),
            "oblique" => Oblique(5),
            "oblique-clip" => Oblique(.5),
            "axial" => Parallel(0),
            "tangent" => Tangent(2),
            "parabolic" => Tangent(1),
            "hyperbolic" => Parallel(1),
            _ => Flat(14),
        };
        var result = SurfaceIntersections.IntersectConePlane(Cone, WholeCone, plane, LargePlane);
        var observations = await SolidCoreReference.ReadObservations("surface_sections", "TEDTOOLKIT_SURFACE_SECTIONS_SOLIDCORE_REFERENCE");
        var key = $"cone-plane-{fixture}";
        var count = observations[key];
        var curves = result.Curves.ToArray();
        await Assert.That(curves.Length).IsEqualTo((int)count[0]);
        await Assert.That(curves.Count(piece => piece.IsTangent)).IsEqualTo((int)count[1]);
        await Assert.That(count[2] == 1).IsEqualTo(fixture is "parabolic" or "hyperbolic");
        await Assert.That(result.Points.Length).IsEqualTo(0);
        var unused = curves.ToList();
        for (var i = 0; i < curves.Length; i++)
        {
            var samples = observations[$"{key}-{i}"];
            var start = ReadPoint(samples, 1);
            var end = ReadPoint(samples, samples.Length - 3);
            var piece = unused.MinBy(candidate => EndGap(candidate.Curve, start, end))!;
            unused.Remove(piece);
            await Assert.That(piece.IsTangent).IsEqualTo(samples[0] == 1);
            await Close(EndGap(piece.Curve, start, end), 0, 2e-9);
            for (var j = 1; j < samples.Length; j += 3)
            {
                var reference = ReadPoint(samples, j);
                var witness = piece.Curve.SolvePoint(reference, new(SingleResult: true)).Single();
                await Close(witness.Distance, 0, count[2] == 1 ? 2e-5 : 2e-9);
            }
            await CheckLifts(result, piece, Cone, plane, LargePlane);
        }
        if (fixture == "transverse")
            await Close(curves.Single().Curve.GetArcLength(relativeTolerance: 1e-10), 3.25 * Math.Tau, 2e-9);
        if (fixture is "axial" or "tangent")
            await Close(curves.Sum(piece => piece.Curve.GetArcLength()), curves.Length * Math.Sqrt(153), 1e-10);
    }

    [Test]
    public async Task Should_clip_an_elliptical_section_in_both_charts()
    {
        var plane = Oblique(5);
        var planeBounds = new Bounds2d(-1, 0, 4, 4);
        var hit = SurfaceIntersections.IntersectConePlane(Cone, new(.3, 0, 2.7, 12), plane, planeBounds);
        var piece = hit.Curves.ToArray().Single();
        var cosine = Math.Cos(.3);
        var height = (5 + cosine) / (1 - .125 * cosine);
        await Close(piece.Curve.Evaluate(piece.Curve.DomainStart).OffsetFrom(Cone.Evaluate(.3, height)).Length, 0, 2e-10);
        var last = new Point3d(-1, Math.Sqrt(3.125 * 3.125 - 1), 4.5);
        await Close(piece.Curve.Evaluate(piece.Curve.DomainEnd).OffsetFrom(last).Length, 0, 2e-10);
        await CheckLifts(hit, piece, Cone, plane, planeBounds);
    }

    [Test]
    public async Task Should_lift_a_section_of_a_narrowing_cone_on_a_rotated_chart()
    {
        await Assert.That(Frame3d.TryCreateFromStep(new(3, 4, -5), new(1, 2, 3), new(2, -1, 1), out var frame)).IsTrue();
        var cone = new ConeSurface3d(frame, 5, Math.Atan(-.25));
        var center = frame.ToWorld(new Point3d(0, 0, 5));
        var plane = new PlanarSurface3d(center, frame.ToWorld(new Vector3d(.2, -2, 0)), frame.ToWorld(new Vector3d(-2, 0, -.6)));
        var result = SurfaceIntersections.IntersectConePlane(cone, new(-.71, 0, Math.Tau - .71, 12), plane, LargePlane);
        var piece = result.Curves.ToArray().Single();
        await CheckLifts(result, piece, cone, plane, LargePlane);
        var span = new ParameterInterval(piece.Curve.DomainStart, piece.Curve.DomainEnd);
        await Close(piece.Curve.Evaluate(span.Min).OffsetFrom(piece.Curve.Evaluate(span.Max)).Length, 0, 1e-11);
    }

    [Test]
    [Arguments(true)]
    [Arguments(false)]
    public async Task Should_return_one_apex_contact_when_all_curves_are_clipped_away(bool transverse)
    {
        var cone = new ConeSurface3d(Frame3d.Identity, 0, Math.Atan(.25));
        var plane = transverse ? Flat(0) : Parallel(0);
        var clip = transverse ? LargePlane : new Bounds2d(-1, -2, 1, 0);
        var hit = SurfaceIntersections.IntersectConePlane(cone, WholeCone, plane, clip);
        await Assert.That(hit.Curves.Length).IsEqualTo(0);
        var contact = hit.Points.ToArray().Single();
        await Assert.That(contact.Point).IsEqualTo(default(Point3d));
        await Assert.That(hit.Cone.Spline.Evaluate(contact.FirstParameters.X, contact.FirstParameters.Y)).IsEqualTo(contact.Point);
        await Assert.That(plane.Evaluate(contact.SecondParameters.X, contact.SecondParameters.Y)).IsEqualTo(contact.Point);
    }

    [Test]
    public async Task Should_keep_the_shared_apex_as_a_generator_endpoint()
    {
        var cone = new ConeSurface3d(Frame3d.Identity, 0, Math.Atan(.25));
        var plane = Parallel(0);
        var hit = SurfaceIntersections.IntersectConePlane(cone, WholeCone, plane, LargePlane);
        await Assert.That(hit.Curves.Length).IsEqualTo(2);
        await Assert.That(hit.Points.Length).IsEqualTo(0);
        foreach (var piece in hit.Curves.ToArray())
        {
            await Assert.That(piece.Curve.Evaluate(piece.Curve.DomainStart)).IsEqualTo(default(Point3d));
            await CheckLifts(hit, piece, cone, plane, LargePlane);
        }
    }

    [Test]
    public async Task Should_keep_a_near_tangent_generator_with_a_bounded_plane_lift()
    {
        var plane = Tangent(2 + .4e-6);
        var hit = SurfaceIntersections.IntersectConePlane(Cone, WholeCone, plane, LargePlane);
        var piece = hit.Curves.ToArray().Single();
        await Assert.That(piece.IsTangent).IsTrue();
        await Assert.That(piece.Curve.Degree).IsEqualTo(1);
        await Close(piece.PlaneLiftDeviationBound, .4e-6 / Math.Sqrt(1.0625), 1e-12);
        await CheckLifts(hit, piece, Cone, plane, LargePlane);
    }

    [Test]
    public async Task Should_keep_two_generators_when_their_gap_exceeds_model_tolerance()
    {
        var cone = new ConeSurface3d(Frame3d.Identity, 100, Math.Atan(.25));
        var slope = Math.Tan(cone.HalfAngleRadians);
        var plane = new PlanarSurface3d(new(0, 0, -100 / slope), new(slope - 1e-15, 0, 1), new(0, 1, 0));
        var clip = new Bounds2d(0, -1, 500, 1);
        var hit = SurfaceIntersections.IntersectConePlane(cone, WholeCone, plane, clip);
        var pair = hit.Curves.ToArray();
        await Assert.That(pair.Length).IsEqualTo(2);
        var a = pair[0].Curve.Evaluate(pair[0].Curve.DomainStart);
        var b = pair[1].Curve.Evaluate(pair[1].Curve.DomainStart);
        await Assert.That(a.OffsetFrom(b).Length).IsGreaterThan(5e-6);
        foreach (var piece in pair)
        {
            await Assert.That(piece.IsTangent).IsFalse();
            await CheckLifts(hit, piece, cone, plane, clip);
        }
    }

    private static PlanarSurface3d Flat(double height) => new(new(0, 0, height), new(1, 0, 0), new(0, 1, 0));
    private static PlanarSurface3d Oblique(double height) => new(new(0, 0, height), new(1, 0, .5), new(0, 1, 0));
    private static PlanarSurface3d Parallel(double offset) => new(new(offset, 0, 0), new(0, 1, 0), new(0, 0, 1));
    private static PlanarSurface3d Tangent(double offset) => new(new(offset, 0, 0), new(.25, 0, 1), new(0, 1, 0));

    private static async Task CheckLifts(ConePlaneIntersection result, ConePlaneIntersectionCurve piece,
        ConeSurface3d cone, PlanarSurface3d plane, Bounds2d rectangle)
    {
        var interval = new ParameterInterval(piece.Curve.DomainStart, piece.Curve.DomainEnd);
        await Assert.That(new ParameterInterval(piece.ConeParameters.DomainStart, piece.ConeParameters.DomainEnd)).IsEqualTo(interval);
        await Assert.That(new ParameterInterval(piece.PlaneParameters.DomainStart, piece.PlaneParameters.DomainEnd)).IsEqualTo(interval);
        await Assert.That(piece.PlaneLiftDeviationBound).IsLessThanOrEqualTo(Tolerance);
        for (var i = 0; i <= 128; i++)
        {
            var t = interval.Evaluate(i / 128d);
            var point = piece.Curve.Evaluate(t);
            var uv = piece.ConeParameters.Evaluate(t);
            var onPlane = piece.PlaneParameters.Evaluate(t);
            var local = cone.Frame.ToLocal(point);
            await Close(double.Hypot(local.X, local.Y), cone.RadiusAtOrigin + local.Z * Math.Tan(cone.HalfAngleRadians), 1e-10);
            var clamped = result.Cone.ModeledDomain.Clamp(new Point2d(uv.X, uv.Y));
            await Close(double.Hypot(clamped.X - uv.X, clamped.Y - uv.Y), 0, 1e-10);
            await Close(result.Cone.Spline.Evaluate(clamped.X, clamped.Y).OffsetFrom(point).Length, 0, 1e-10);
            var boundedPlane = rectangle.Clamp(new Point2d(onPlane.X, onPlane.Y));
            await Close(double.Hypot(boundedPlane.X - onPlane.X, boundedPlane.Y - onPlane.Y), 0, 1e-10);
            await Close(plane.Evaluate(onPlane.X, onPlane.Y).OffsetFrom(point).Length, 0, piece.PlaneLiftDeviationBound + 1e-11);
        }
    }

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
