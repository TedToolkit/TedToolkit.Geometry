namespace TedToolkit.Geometry.Tests.SurfaceIntersectionCurve3dTests;

internal sealed partial class RadialPairIntersectionTests
{
    private const double Tolerance = 1e-6;
    private static readonly Bounds2d Whole = new(0, 0, Math.Tau, 12);
    private static readonly CylinderSurface3d Cylinder = new(Frame3d.Identity, 5);

    [Test]
    [Arguments("crossing")]
    [Arguments("reversed")]
    [Arguments("tangent")]
    [Arguments("internal-tangent")]
    [Arguments("contained")]
    [Arguments("separate")]
    [Arguments("end-contacts")]
    [Arguments("angular-window")]
    public async Task Should_match_native_parallel_cylinder_sections(string fixture)
    {
        var (origin, radius, firstDomain, secondDomain) = fixture switch
        {
            "crossing" => (new Point3d(6, 0, 0), 5d, new Bounds2d(0, 1, Math.Tau, 4), new Bounds2d(0, 2, Math.Tau, 5)),
            "reversed" => (new Point3d(6, 0, 12), 5d, new Bounds2d(0, 1, Math.Tau, 9), new Bounds2d(0, 2, Math.Tau, 9)),
            "tangent" => (new Point3d(10, 0, 0), 5d, new Bounds2d(0, 0, Math.Tau, 4), Whole),
            "internal-tangent" => (new Point3d(3, 0, 0), 2d, Whole, new Bounds2d(0, 3, Math.Tau, 8)),
            "contained" => (new Point3d(1, 0, 0), 2d, Whole, Whole),
            "separate" => (new Point3d(11, 0, 0), 5d, Whole, Whole),
            "end-contacts" => (new Point3d(6, 0, 0), 5d, new Bounds2d(0, 1, Math.Tau, 4), new Bounds2d(0, 4, Math.Tau, 9)),
            _ => (new Point3d(6, 0, 0), 5d, new Bounds2d(0, 1, Math.PI / 2, 9), new Bounds2d(Math.PI / 2, 3, Math.PI, 10)),
        };
        await Assert.That(Frame3d.TryCreate(origin, new(1, 0, 0), new(0, fixture == "reversed" ? -1 : 1, 0), out var frame)).IsTrue();
        var other = new CylinderSurface3d(frame, radius);
        var hit = SurfaceIntersections.IntersectParallelCylinders(Cylinder, firstDomain, other, secondDomain);
        var native = await ReadNative();
        var key = $"radial-pairs-{fixture}";
        var counts = native[key];
        await Assert.That(hit.Curves.Length).IsEqualTo((int)counts[0]);
        await Assert.That(hit.Points.Length).IsEqualTo((int)counts[1]);
        await Assert.That(hit.Curves.ToArray().Count(curve => curve.IsTangent)).IsEqualTo((int)counts[2]);
        await Assert.That(counts[3]).IsEqualTo(0);
        await Assert.That(hit.SupportingSurfacesCoincident).IsFalse();
        await Assert.That(hit.Overlaps.Length).IsEqualTo(0);
        for (var i = 0; i < counts[0] + counts[1]; i++)
        {
            var values = native[$"{key}-{i}"];
            var point = ReadPoint(values, 1);
            if (values[0] == 2)
            {
                var witness = hit.Points.ToArray().MinBy(sample => sample.Point.OffsetFrom(point).Length);
                await Close(witness.Point.OffsetFrom(point).Length, 0, 1e-10);
                await CheckPoint(hit, witness);
                continue;
            }
            var curve = hit.Curves.ToArray().MinBy(piece => piece.Curve.ControlPoints[0].OffsetFrom(point).Length)!;
            await Assert.That(curve.IsTangent).IsEqualTo(values[0] == 1);
            await Assert.That(curve.Curve.Degree).IsEqualTo(1);
            for (var j = 1; j < values.Length; j += 3)
            {
                var sample = ReadPoint(values, j);
                await Close(curve.Curve.Evaluate(sample.Z).OffsetFrom(sample).Length, 0, 2e-10);
            }
            await CheckLifts(hit, curve);
        }
    }

    [Test]
    public async Task Should_return_the_trimmed_coaxial_region_without_the_native_artificial_seam()
    {
        var hit = SurfaceIntersections.IntersectParallelCylinders(Cylinder, new(0, 1, Math.Tau, 8),
            Cylinder, new(0, 3, Math.Tau, 6));
        var native = await ReadNative();
        var nativeSeam = native["radial-pairs-coaxial-overlap-0"];
        await Assert.That(ReadPoint(nativeSeam, 1)).IsEqualTo(new Point3d(5, 0, 0));
        await Assert.That(ReadPoint(nativeSeam, nativeSeam.Length - 3)).IsEqualTo(new Point3d(5, 0, 12));
        await Assert.That(hit.SupportingSurfacesCoincident).IsTrue();
        var region = hit.Overlaps.ToArray().Single();
        await Assert.That(region.FirstDomain).IsEqualTo(new Bounds2d(0, 3, 4, 6));
        await Assert.That(region.SecondDomain).IsEqualTo(region.FirstDomain);
        var boundaries = hit.Curves.ToArray();
        await Assert.That(boundaries.Length).IsEqualTo(2);
        await Close(boundaries.Sum(piece => piece.Curve.GetArcLength(relativeTolerance: 1e-10)), 10 * Math.Tau, 1e-8);
        await Close(boundaries[0].Curve.ControlPoints[0].Z, 3, 1e-12);
        await Close(boundaries[1].Curve.ControlPoints[0].Z, 6, 1e-12);
        foreach (var piece in boundaries)
            await CheckLifts(hit, piece);
    }

    [Test]
    public async Task Should_match_the_native_coaxial_frustum_circle()
    {
        var cone = new ConeSurface3d(Frame3d.Identity, 4, Math.Atan(.25));
        var result = SurfaceIntersections.IntersectCoaxial(Cylinder, Whole, cone, Whole);
        var native = await ReadNative();
        await Assert.That(native["radial-pairs-coaxial-frustum"][3]).IsEqualTo(1);
        var circle = result.Curves.ToArray().Single();
        var samples = native["radial-pairs-coaxial-frustum-0"];
        for (var i = 1; i < samples.Length; i += 3)
        {
            var distance = circle.Curve.SolvePoint(ReadPoint(samples, i), new(SingleResult: true)).Single().Distance;
            await Close(distance, 0, 2e-5);
        }
        await Close(circle.Curve.GetArcLength(relativeTolerance: 1e-10), 5 * Math.Tau, 1e-9);
        await CheckLifts(result, circle);
    }

    [Test]
    public async Task Should_clip_both_angular_domains_on_a_common_coaxial_section()
    {
        var cone = new ConeSurface3d(Frame3d.Identity, 4, Math.Atan(.25));
        var result = SurfaceIntersections.IntersectCoaxial(cone, new(.3, 0, 1.6, 12),
            Cylinder, new(.8, 0, 2.4, 12));
        var arc = result.Curves.ToArray().Single();
        var start = Cylinder.Evaluate(.8, 4);
        var end = Cylinder.Evaluate(1.6, 4);
        await Close(arc.Curve.ControlPoints[0].OffsetFrom(start).Length, 0, 2e-10);
        await Close(arc.Curve.ControlPoints[^1].OffsetFrom(end).Length, 0, 2e-10);
        await Close(arc.Curve.GetArcLength(relativeTolerance: 1e-10), 5 * .8, 1e-9);
        await CheckLifts(result, arc);
    }

    [Test]
    public async Task Should_keep_a_full_coaxial_cone_section_split_at_two_reversed_chart_seams()
    {
        await Assert.That(Frame3d.TryCreate(new(0, 0, 10), new(0, 1, 0), new(1, 0, 0), out var reverse)).IsTrue();
        var first = new ConeSurface3d(Frame3d.Identity, 2, Math.Atan(.3));
        var second = new ConeSurface3d(reverse, 3, Math.Atan(.2));
        var hit = SurfaceIntersections.IntersectCoaxial(first, new(.3, 0, Math.Tau + .3, 10),
            second, new(.7, 0, Math.Tau + .7, 10));
        var arcs = hit.Curves.ToArray();
        await Assert.That(arcs.Length).IsEqualTo(2);
        await Assert.That(hit.Points.Length).IsEqualTo(0);
        await Close(arcs.Sum(piece => piece.Curve.GetArcLength(relativeTolerance: 1e-10)), 3.8 * Math.Tau, 2e-9);
        foreach (var piece in arcs)
        {
            await Close(piece.Curve.ControlPoints[0].Z, 6, 1e-11);
            var trim = piece.SecondParameters;
            await Assert.That(trim.Evaluate(trim.DomainStart).X).IsGreaterThan(trim.Evaluate(trim.DomainEnd).X);
            await Close(trim.ControlPoints[0].Y, 4, 1e-11);
            await CheckLifts(hit, piece);
        }
    }

    [Test]
    public async Task Should_return_only_one_apex_when_opposing_nappes_have_disjoint_sweeps()
    {
        await Assert.That(Frame3d.TryCreate(default, new(1, 0, 0), new(0, -1, 0), out var reverse)).IsTrue();
        var first = new ConeSurface3d(Frame3d.Identity, 0, Math.Atan(.25));
        var second = new ConeSurface3d(reverse, 0, Math.Atan(.25));
        var result = SurfaceIntersections.IntersectCoaxial(first, new(.2, 0, .4, 3), second, new(.8, 0, 1.4, 3));
        await Assert.That(result.Curves.Length + result.Overlaps.Length).IsEqualTo(0);
        var contact = result.Points.ToArray().Single();
        await Assert.That(contact.Point).IsEqualTo(default(Point3d));
        await CheckPoint(result, contact);
    }

    [Test]
    public async Task Should_bound_a_partial_coincident_region_on_all_four_sides()
    {
        var hit = SurfaceIntersections.IntersectParallelCylinders(Cylinder, new(.2, 1, 2, 8),
            Cylinder, new(.65, 3, 1.6, 6));
        await Assert.That(hit.Overlaps.Length).IsEqualTo(1);
        var curves = hit.Curves.ToArray();
        await Assert.That(curves.Length).IsEqualTo(4);
        await Close(curves.Sum(piece => piece.Curve.GetArcLength(relativeTolerance: 1e-10)), 2 * (3 + 5 * .95), 2e-9);
        foreach (var piece in curves)
            await CheckLifts(hit, piece);
    }

    [Test]
    public async Task Should_keep_both_shared_generators_of_complementary_sweeps()
    {
        var hit = SurfaceIntersections.IntersectParallelCylinders(Cylinder, new(0, 1, Math.PI, 8),
            Cylinder, new(Math.PI, 3, Math.Tau, 6));
        await Assert.That(hit.Overlaps.Length + hit.Points.Length).IsEqualTo(0);
        var curves = hit.Curves.ToArray();
        await Assert.That(curves.Length).IsEqualTo(2);
        await Close(curves.Sum(piece => piece.Curve.GetArcLength()), 6, 1e-10);
        foreach (var piece in curves)
        {
            await Assert.That(piece.Curve.Degree).IsEqualTo(1);
            await CheckLifts(hit, piece);
        }
    }

    [Test]
    public async Task Should_bound_a_near_tangent_generator_for_separate_parallel_axes()
    {
        const double gap = .5e-6;
        var b = new CylinderSurface3d(Frame3d.Identity.Translate(new(10 + gap, 0, 0)), 5);
        var result = SurfaceIntersections.IntersectParallelCylinders(Cylinder, Whole, b, Whole);
        var curve = result.Curves.ToArray().Single();
        await Assert.That(curve.IsTangent).IsTrue();
        await Close(curve.LiftDeviationBound, gap, 1e-12);
        await CheckLifts(result, curve);
    }

    [Test]
    public async Task Should_keep_a_crossing_circle_in_a_thin_common_height_interval()
    {
        var cone = new ConeSurface3d(Frame3d.Identity, 4, Math.Atan(.25));
        var thin = new Bounds2d(0, 4 - 1e-8, Math.Tau, 4 + 1e-8);
        var result = SurfaceIntersections.IntersectCoaxial(Cylinder, thin, cone, thin);
        await Assert.That(result.SupportingSurfacesCoincident).IsFalse();
        await Assert.That(result.Overlaps.Length).IsEqualTo(0);
        var curve = result.Curves.ToArray().Single();
        await Close(curve.Curve.ControlPoints[0].Z, 4, 1e-12);
        await CheckLifts(result, curve);
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("surface_sections", "TEDTOOLKIT_SURFACE_SECTIONS_SOLIDCORE_REFERENCE");

    private static async Task CheckLifts(RadialSurfaceIntersection hit, RadialSurfaceIntersectionCurve curve)
    {
        var range = new ParameterInterval(curve.Curve.DomainStart, curve.Curve.DomainEnd);
        await Assert.That(new ParameterInterval(curve.FirstParameters.DomainStart, curve.FirstParameters.DomainEnd)).IsEqualTo(range);
        await Assert.That(new ParameterInterval(curve.SecondParameters.DomainStart, curve.SecondParameters.DomainEnd)).IsEqualTo(range);
        await Assert.That(curve.LiftDeviationBound).IsLessThanOrEqualTo(Tolerance);
        for (var i = 0; i <= 128; i++)
        {
            var t = range.Evaluate(i / 128d);
            var p = curve.Curve.Evaluate(t);
            var a = curve.FirstParameters.Evaluate(t);
            var b = curve.SecondParameters.Evaluate(t);
            await CheckLift(hit.FirstSurface, new(a.X, a.Y), p, curve.LiftDeviationBound);
            await CheckLift(hit.SecondSurface, new(b.X, b.Y), p, curve.LiftDeviationBound);
        }
    }

    private static async Task CheckPoint(RadialSurfaceIntersection hit, SurfaceIntersectionSample sample)
    {
        await CheckLift(hit.FirstSurface, sample.FirstParameters, sample.Point, Tolerance);
        await CheckLift(hit.SecondSurface, sample.SecondParameters, sample.Point, Tolerance);
    }

    private static async Task CheckLift(SurfaceSplineForm form, Point2d uv, Point3d point, double bound)
    {
        var inside = form.ModeledDomain.Clamp(uv);
        await Close(double.Hypot(uv.X - inside.X, uv.Y - inside.Y), 0, 1e-11);
        var mapped = form.Spline.Evaluate(inside.X, inside.Y);
        await Close(mapped.OffsetFrom(point).Length, 0, bound + 1e-11);
    }

    private static Point3d ReadPoint(double[] x, int i) => new(x[i], x[i + 1], x[i + 2]);

    private static async Task Close(double actual, double expected, double tolerance) =>
        await Assert.That(Math.Abs(actual - expected)).IsLessThanOrEqualTo(tolerance);
}
