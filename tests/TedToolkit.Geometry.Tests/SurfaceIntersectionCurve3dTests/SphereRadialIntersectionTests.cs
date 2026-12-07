namespace TedToolkit.Geometry.Tests.SurfaceIntersectionCurve3dTests;

internal sealed class SphereRadialIntersectionTests
{
    private static readonly Bounds2d WholeSphere = new(0, -Math.PI / 2, Math.Tau, Math.PI / 2);

    [Test]
    [Arguments("cylinder")]
    [Arguments("frustum")]
    [Arguments("frustum-upper")]
    [Arguments("apex")]
    public async Task Should_match_native_coaxial_sections_and_apex_contact(string fixture)
    {
        var isApex = fixture == "apex";
        var isUpper = fixture == "frustum-upper";
        var tolerance = isApex ? 1e-3 : 1e-6;
        var halfAngle = isApex ? 70 * Math.PI / 180 : Math.Atan(.25);
        var sphereRadius = isApex ? double.Hypot(2 * tolerance * Math.Sin(halfAngle), 2 + 2 * tolerance * Math.Cos(halfAngle)) : 5;
        var sphere = new SphereSurface3d(Frame3d.Identity.Translate(new(0, 0, isApex ? 2 : 6)), sphereRadius);
        var domain = new Bounds2d(0, isUpper ? 6 : 0, Math.Tau, isApex ? 1 : 12);
        var result = fixture == "cylinder"
            ? SurfaceIntersections.IntersectSphereCylinder(sphere, WholeSphere, new(Frame3d.Identity, 2), domain, tolerance)
            : SurfaceIntersections.IntersectSphereCone(sphere, WholeSphere, new(Frame3d.Identity, isApex ? 0 : 2, halfAngle), domain, tolerance);
        var native = await SolidCoreReference.ReadObservations("surface_sections", "TEDTOOLKIT_SURFACE_SECTIONS_SOLIDCORE_REFERENCE");
        var counts = native[fixture];
        await Assert.That(result.Arcs.Length).IsEqualTo((int)counts[0]);
        await Assert.That(result.Points.Length).IsEqualTo((int)counts[1]);
        var available = result.Arcs.ToArray().ToList();
        for (var i = 0; i < counts[0] + counts[1]; i++)
        {
            var samples = native[$"{fixture}-{i}"];
            var start = ReadPoint(samples, 1);
            if (samples[0] == 1)
            {
                var point = result.Points.ToArray().Single();
                await Close(point.Point.OffsetFrom(start).Length, 0, 1e-11);
                await Close(result.Radial.Spline.Evaluate(point.SecondParameters.X, point.SecondParameters.Y).OffsetFrom(start).Length, 0, 1e-11);
                await Close(result.Sphere.Spline.Evaluate(point.FirstParameters.X, point.FirstParameters.Y).OffsetFrom(start).Length, 0, tolerance);
                continue;
            }
            var piece = available.MinBy(arc => Math.Abs(arc.Curve.Evaluate(arc.Curve.DomainStart).Z - start.Z))!;
            available.Remove(piece);
            var radialDistance = double.Hypot(start.X, start.Y);
            await Close(piece.Curve.GetArcLength(relativeTolerance: 1e-10), Math.Tau * radialDistance, 2e-9);
            for (var j = 1; j < samples.Length; j += 3)
            {
                var point = ReadPoint(samples, j);
                var nearest = piece.Curve.SolvePoint(point, new(SingleResult: true)).Single();
                await Close(nearest.Distance, 0, 2e-9);
            }
            await CheckLifts(result, piece, sphere, tolerance);
        }
    }

    [Test]
    public async Task Should_clip_both_input_longitude_windows()
    {
        var sphere = new SphereSurface3d(Frame3d.Identity.Translate(new(0, 0, 6)), 5);
        var cylinder = new CylinderSurface3d(Frame3d.Identity, 2);
        var hit = SurfaceIntersections.IntersectSphereCylinder(sphere, new(.6, 0, 1.6, Math.PI / 2),
            cylinder, new(.2, 0, 1.15, 12));
        var arc = hit.Arcs.ToArray().Single();
        var height = 6 + Math.Sqrt(21);
        await Close(arc.Curve.Evaluate(arc.Curve.DomainStart).OffsetFrom(At(.6, height)).Length, 0, 1e-10);
        await Close(arc.Curve.Evaluate(arc.Curve.DomainEnd).OffsetFrom(At(1.15, height)).Length, 0, 1e-10);
        await Close(arc.Curve.GetArcLength(relativeTolerance: 1e-10), 2 * (1.15 - .6), 1e-9);
        await CheckLifts(hit, arc, sphere, 1e-6);

        static Point3d At(double angle, double height) => new(2 * Math.Cos(angle), 2 * Math.Sin(angle), height);
    }

    [Test]
    public async Task Should_split_a_cylinder_circle_at_the_sphere_seam()
    {
        await Assert.That(Frame3d.TryCreate(new(0, 0, 6), new(0, 1, 0), new(-1, 0, 0), out var frame)).IsTrue();
        var sphere = new SphereSurface3d(frame, 5);
        var cylinder = new CylinderSurface3d(Frame3d.Identity, 2);
        var hit = SurfaceIntersections.IntersectSphereCylinder(sphere, WholeSphere, cylinder, new(0, 0, Math.Tau, 6));
        var arcs = hit.Arcs.ToArray();
        await Assert.That(arcs.Length).IsEqualTo(2);
        await Close(arcs.Sum(arc => arc.Curve.GetArcLength(relativeTolerance: 1e-10)), 2 * Math.Tau, 1e-9);
        foreach (var arc in arcs)
            await CheckLifts(hit, arc, sphere, 1e-6);
    }

    [Test]
    public async Task Should_keep_the_same_circle_when_a_sphere_pole_cuts_a_cylinder_arc()
    {
        await Assert.That(Frame3d.TryCreateFromStep(default, new(.6, 0, .8), new(0, 1, 0), out var frame)).IsTrue();
        var sphere = new SphereSurface3d(frame, 5);
        var cylinder = new CylinderSurface3d(Frame3d.Identity, 3);
        var hit = SurfaceIntersections.IntersectSphereCylinder(sphere, WholeSphere, cylinder, new(-.25, 0, Math.Tau - .25, 5));
        var arcs = hit.Arcs.ToArray();
        await Assert.That(arcs.Length).IsGreaterThanOrEqualTo(2);
        await Close(arcs.Sum(arc => arc.Curve.GetArcLength(relativeTolerance: 1e-10)), 3 * Math.Tau, 1e-9);
        var north = new Point3d(3, 0, 4);
        var ends = arcs.SelectMany(arc => new[] { arc.Curve.Evaluate(arc.Curve.DomainStart), arc.Curve.Evaluate(arc.Curve.DomainEnd) });
        await Assert.That(ends.Count(point => point.OffsetFrom(north).Length < 1e-10)).IsEqualTo(2);
        foreach (var arc in arcs)
            await CheckLifts(hit, arc, sphere, 1e-6);
    }

    [Test]
    public async Task Should_retain_a_tangent_circle_on_a_reversed_cone()
    {
        var cone = new ConeSurface3d(Frame3d.Identity, 4, -Math.PI / 4);
        var sphere = new SphereSurface3d(Frame3d.Identity, Math.Sqrt(8));
        var hit = SurfaceIntersections.IntersectSphereCone(sphere, WholeSphere, cone, new(0, 0, Math.Tau, 3));
        var arc = hit.Arcs.ToArray().Single();
        await Close(arc.Curve.Evaluate(arc.Curve.DomainStart).Z, 2, 1e-7);
        await Close(arc.Curve.GetArcLength(relativeTolerance: 1e-10), 2 * Math.Tau, 1e-6);
        await CheckLifts(hit, arc, sphere, 1e-6);
    }

    [Test]
    public async Task Should_return_no_section_for_disjoint_coaxial_and_offset_patches()
    {
        var sphere = new SphereSurface3d(Frame3d.Identity, 1);
        var cylinder = new CylinderSurface3d(Frame3d.Identity, 2);
        var extent = new Bounds2d(0, -2, Math.Tau, 2);
        var empty = SurfaceIntersections.IntersectSphereCylinder(sphere, WholeSphere, cylinder, extent);
        await Assert.That(empty.Arcs.Length + empty.Points.Length).IsEqualTo(0);
        var offset = new SphereSurface3d(Frame3d.Identity.Translate(new(.001, 0, 0)), 1);
        var offsetEmpty = SurfaceIntersections.IntersectSphereCylinder(offset, WholeSphere, cylinder, extent);
        await Assert.That(offsetEmpty.Arcs.Length + offsetEmpty.Points.Length).IsEqualTo(0);
    }

    private static async Task CheckLifts(SphereRadialIntersection hit, SphereRadialIntersectionArc arc, SphereSurface3d sphere, double tolerance)
    {
        await Assert.That(arc.SphereLiftDeviationBound).IsLessThanOrEqualTo(tolerance);
        var range = new ParameterInterval(arc.Curve.DomainStart, arc.Curve.DomainEnd);
        await Assert.That(new ParameterInterval(arc.SphereParameters.DomainStart, arc.SphereParameters.DomainEnd)).IsEqualTo(range);
        await Assert.That(new ParameterInterval(arc.RadialParameters.DomainStart, arc.RadialParameters.DomainEnd)).IsEqualTo(range);
        for (var i = 0; i <= 128; i++)
        {
            var t = range.Evaluate(i / 128d);
            var point = arc.Curve.Evaluate(t);
            var a = arc.SphereParameters.Evaluate(t);
            var b = arc.RadialParameters.Evaluate(t);
            await Close(point.OffsetFrom(sphere.Frame.Origin).Length, sphere.Radius, tolerance);
            await VerifyLift(hit.Sphere, a, point, arc.SphereLiftDeviationBound + 1e-11);
            await VerifyLift(hit.Radial, b, point, 1e-11);
        }
    }

    private static async Task VerifyLift(SurfaceSplineForm form, Point3d uv, Point3d point, double tolerance)
    {
        var within = form.ModeledDomain.Clamp(new Point2d(uv.X, uv.Y));
        await Close(double.Hypot(uv.X - within.X, uv.Y - within.Y), 0, 1e-11);
        await Close(form.Spline.Evaluate(within.X, within.Y).OffsetFrom(point).Length, 0, tolerance);
    }

    private static Point3d ReadPoint(double[] values, int index) => new(values[index], values[index + 1], values[index + 2]);

    private static async Task Close(double actual, double expected, double tolerance) =>
        await Assert.That(Math.Abs(actual - expected)).IsLessThanOrEqualTo(tolerance);
}
