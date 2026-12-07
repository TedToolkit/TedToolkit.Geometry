namespace TedToolkit.Geometry.Tests.SurfaceIntersectionsTests;

internal sealed class IntersectSphereRadialTests
{
    private const double Tolerance = 1e-6;
    private static readonly Bounds2d WholeSphere = new(0, -Math.PI / 2, Math.Tau, Math.PI / 2);
    private static readonly Bounds2d WholeRadial = new(0, 0, Math.Tau, 12);
    private static readonly CylinderSurface3d Cylinder = new(Frame3d.Identity, 2);

    /// <summary>Compares the classification, connected components, and spatial locus with pinned Rust scenes.</summary>
    [Test]
    [Arguments("two-loops", 2)]
    [Arguments("one-loop", 1)]
    [Arguments("external-contact", 0)]
    [Arguments("external-gap", 0)]
    [Arguments("inside-gap", 0)]
    [Arguments("clipped-window", 1)]
    [Arguments("growing-cone", 1)]
    [Arguments("narrowing-cone", 1)]
    [Arguments("common-apex", 1)]
    public async Task Should_match_native_off_axis_sphere_and_radial_sections(string fixture, int components)
    {
        var (offset, height, radius, low, high, tilted) = fixture switch
        {
            "two-loops" => (1d, 6d, 4d, 2d, 2d, false),
            "external-contact" => (4d, 6d, 2d, 2d, 2d, false),
            "external-gap" => (4.4, 6d, 2d, 2d, 2d, false),
            "inside-gap" => (.4, 6d, 1.2, 2d, 2d, false),
            "clipped-window" => (2.2, 6d, 2.8, 2d, 2d, true),
            "growing-cone" => (3d, 6d, 2.5, 1d, 3d, false),
            "narrowing-cone" => (1.5, 6d, 3d, 3d, 1d, true),
            "common-apex" => (3d, 0d, 3d, 0d, 3d, false),
            _ => (3d, 6d, 2d, 2d, 2d, false),
        };
        var frame = Frame3d.Identity.Translate(new(offset, 0, height));
        if (tilted)
            await Assert.That(Frame3d.TryCreate(frame.Origin, new(0, 0, 1), new(0, 1, 0), out frame)).IsTrue();
        var sphere = new SphereSurface3d(frame, radius);
        var radial = fixture == "clipped-window" ? new Bounds2d(Degrees(20), 5.5, Degrees(155), 9.5) : WholeRadial;
        var slope = (high - low) / 12;
        var hit = low == high ? SurfaceIntersections.IntersectSphereCylinder(sphere, WholeSphere, Cylinder, radial) :
            SurfaceIntersections.IntersectSphereCone(sphere, WholeSphere, new(Frame3d.Identity, low, Math.Atan(slope)), radial);
        var arcs = hit.Arcs.ToArray();
        var points = hit.Points.ToArray();
        var native = await SolidCoreReference.ReadObservations("surface_sections", "TEDTOOLKIT_SURFACE_SECTIONS_SOLIDCORE_REFERENCE");
        var key = $"off-axis-{fixture}";
        await Assert.That(points.Length).IsEqualTo((int)native[key][1]);
        await Assert.That(CountComponents(arcs)).IsEqualTo(components);
        for (var i = 0; i < (int)(native[key][0] + native[key][1]); i++)
        {
            var row = native[$"{key}-{i}"];
            for (var j = 1; j < row.Length; j += 3)
            {
                var point = new Point3d(row[j], row[j + 1], row[j + 2]);
                var gap = row[0] == 2 ? points.Single().Point.OffsetFrom(point).Length : ClosestGap(arcs, point);
                await Close(gap, 0, row[0] == 2 ? Tolerance : 3e-5);
            }
        }
        foreach (var point in points)
            await CheckPoint(hit, point);
        await CheckCurves(hit);
        await CheckGeneratorCoverage(hit, sphere, WholeSphere, radial, low, slope);
    }

    /// <summary>Checks the intersections of the trace with the sphere's latitude and longitude bounds.</summary>
    [Test]
    public async Task Should_clip_against_spherical_latitude_and_longitude()
    {
        var sphere = new SphereSurface3d(Frame3d.Identity.Translate(new(3, 0, 6)), 2);
        var start = OnUpperBranch(.2);
        var end = OnUpperBranch(.5);
        var a = sphere.Frame.ToLocal(start);
        var b = sphere.Frame.ToLocal(end);
        var sphereDomain = new Bounds2d(Math.Atan2(b.Y, b.X), .1, Math.PI, Math.Atan2(a.Z, double.Hypot(a.X, a.Y)));
        var radialDomain = new Bounds2d(.1, 6, .6, 8);
        var result = SurfaceIntersections.IntersectSphereCylinder(sphere, sphereDomain, Cylinder, radialDomain);
        var arc = result.Arcs.ToArray().Single();
        await Assert.That(result.Points.Length).IsEqualTo(0);
        await Close(arc.Curve.ControlPoints[0].OffsetFrom(start).Length, 0, 1e-8);
        await Close(arc.Curve.ControlPoints[^1].OffsetFrom(end).Length, 0, 1e-8);
        await CheckCurves(result);
        await CheckGeneratorCoverage(result, sphere, sphereDomain, radialDomain, 2, 0);

        static Point3d OnUpperBranch(double angle)
        {
            var (sin, cos) = Math.SinCos(angle);
            return new(2 * cos, 2 * sin, 6 + Math.Sqrt(12 * cos - 9));
        }
    }

    /// <summary>Verifies that the two pole endpoints capture different limiting longitudes.</summary>
    [Test]
    public async Task Should_split_a_trace_at_the_sphere_pole()
    {
        await Assert.That(Frame3d.TryCreateFromStep(new(1, 0, 6), new(.5, 0, Math.Sqrt(.75)), new(0, 1, 0), out var frame)).IsTrue();
        var sphere = new SphereSurface3d(frame, 2);
        var hit = SurfaceIntersections.IntersectSphereCylinder(sphere, WholeSphere, Cylinder, new(.3, 0, .3 + Math.Tau, 12));
        var arcs = hit.Arcs.ToArray();
        var pole = new Point3d(2, 0, 6 + Math.Sqrt(3));
        var uv = arcs.SelectMany(piece => new[] { piece.Curve.DomainStart, piece.Curve.DomainEnd }
            .Where(t => piece.Curve.Evaluate(t).OffsetFrom(pole).Length <= 1e-8)
            .Select(t => piece.SphereParameters.Evaluate(t))).ToArray();
        await Assert.That(uv.Length).IsEqualTo(2);
        await Close(Math.Abs(uv[0].X - uv[1].X), 2, 1e-9);
        foreach (var sample in uv)
            await Close(sample.Y, hit.Sphere.ModeledDomain.V.Max, 1e-10);
        await Assert.That(hit.Points.Length).IsEqualTo(0);
        await CheckCurves(hit);
    }

    /// <summary>Keeps a shared apex as one contact when all non-apex roots lie outside the cone.</summary>
    [Test]
    public async Task Should_keep_an_isolated_apex_in_a_partial_cone()
    {
        var sphere = new SphereSurface3d(Frame3d.Identity.Translate(new(.6, 0, -2)), Math.Sqrt(4.36));
        var cone = new ConeSurface3d(Frame3d.Identity, 0, Math.Atan(.25));
        var radial = new Bounds2d(.4, 0, 1.8, 12);
        var hit = SurfaceIntersections.IntersectSphereCone(sphere, WholeSphere, cone, radial);
        await Assert.That(hit.Arcs.Length).IsEqualTo(0);
        var apex = hit.Points.ToArray().Single();
        await Close(apex.Point.OffsetFrom(default).Length, 0, 1e-12);
        await CheckPoint(hit, apex);
        var excluded = SurfaceIntersections.IntersectSphereCone(sphere, new(0, -1.5, .7, 1.5), cone, radial);
        await Assert.That(excluded.Points.Length + excluded.Arcs.Length).IsEqualTo(0);
    }

    /// <summary>Preserves a crossing loop when a small axis offset resolves a coaxial tangency.</summary>
    [Test]
    public async Task Should_keep_the_loop_created_by_a_small_axis_offset()
    {
        const double offset = 1e-6;
        var sphere = new SphereSurface3d(Frame3d.Identity.Translate(new(offset, 0, 6)), 2);
        var hit = SurfaceIntersections.IntersectSphereCylinder(sphere, WholeSphere, Cylinder, WholeRadial);
        await Assert.That(CountComponents(hit.Arcs.ToArray())).IsEqualTo(1);
        await Assert.That(hit.Points.Length).IsEqualTo(0);
        var reach = Math.Sqrt(offset * (4 - offset));
        await Close(ClosestGap(hit.Arcs.ToArray(), new(2, 0, 6 + reach)), 0, 1e-9);
        await Close(ClosestGap(hit.Arcs.ToArray(), new(2, 0, 6 - reach)), 0, 1e-9);
        await CheckCurves(hit);
    }

    private static async Task CheckGeneratorCoverage(SphereRadialIntersection hit, SphereSurface3d sphere,
        Bounds2d sphereDomain, Bounds2d radial, double radiusAtOrigin, double slope)
    {
        var arcs = hit.Arcs.ToArray();
        var anchor = radial.V.Midpoint;
        for (var i = 0; i < 96; i++)
        {
            var angle = radial.U.Evaluate((i + .37) / 96);
            var (sin, cos) = Math.SinCos(angle);
            var radius = radiusAtOrigin + slope * anchor;
            var p = new Point3d(radius * cos, radius * sin, anchor);
            var direction = new Vector3d(slope * cos, slope * sin, 1);
            var offset = p.OffsetFrom(sphere.Frame.Origin);
            var a = direction.LengthSquared;
            var b = direction.Dot(offset);
            var c = offset.LengthSquared - sphere.Radius * sphere.Radius;
            var discriminant = Math.FusedMultiplyAdd(b, b, -a * c);
            if (discriminant < 0)
                continue;
            var root = Math.Sqrt(discriminant);
            foreach (var delta in new[] { (-b - root) / a, (-b + root) / a })
            {
                var h = anchor + delta;
                if (!radial.V.Contains(h) || radiusAtOrigin + slope * h <= 1e-11)
                    continue;
                var point = p.Along(direction, delta);
                var q = sphere.Frame.ToLocal(point);
                var longitude = (Math.Atan2(q.Y, q.X) - sphereDomain.U.Min + Math.Tau) % Math.Tau;
                var latitude = Math.Atan2(q.Z, double.Hypot(q.X, q.Y));
                if (longitude > sphereDomain.Width || !sphereDomain.V.Contains(latitude))
                    continue;
                var u = ConicSplineForm.ParameterAtAngle(angle - radial.U.Min);
                if (!arcs.Any(arc => GapAtAngle(arc, u, point) <= Tolerance))
                    await Close(ClosestGap(arcs, point), 0, Tolerance);
            }
        }
    }

    private static double GapAtAngle(SphereRadialIntersectionArc arc, double u, Point3d point)
    {
        var trim = arc.RadialParameters;
        var lo = trim.DomainStart;
        var hi = trim.DomainEnd;
        if (u < trim.Evaluate(lo).X - 1e-10 || u > trim.Evaluate(hi).X + 1e-10)
            return double.PositiveInfinity;
        for (var i = 0; i < 38; i++)
        {
            var mid = lo + (hi - lo) / 2;
            if (trim.Evaluate(mid).X < u)
                lo = mid;
            else
                hi = mid;
        }
        return arc.Curve.Evaluate(lo + (hi - lo) / 2).OffsetFrom(point).Length;
    }

    private static int CountComponents(SphereRadialIntersectionArc[] source)
    {
        var remaining = source.ToList();
        var count = 0;
        while (remaining.Count > 0)
        {
            var queue = new Queue<SphereRadialIntersectionArc>();
            queue.Enqueue(remaining[^1]);
            remaining.RemoveAt(remaining.Count - 1);
            count++;
            while (queue.TryDequeue(out var arc))
            {
                var first = arc.Curve.ControlPoints[0];
                var last = arc.Curve.ControlPoints[^1];
                foreach (var piece in remaining.Where(piece => HasEnd(piece, first) || HasEnd(piece, last)).ToArray())
                {
                    remaining.Remove(piece);
                    queue.Enqueue(piece);
                }
            }
        }
        return count;

        static bool HasEnd(SphereRadialIntersectionArc arc, Point3d point) =>
            arc.Curve.ControlPoints[0].OffsetFrom(point).Length <= 1e-8 ||
            arc.Curve.ControlPoints[^1].OffsetFrom(point).Length <= 1e-8;
    }

    private static async Task CheckCurves(SphereRadialIntersection hit)
    {
        foreach (var arc in hit.Arcs.ToArray())
        {
            var range = new ParameterInterval(arc.Curve.DomainStart, arc.Curve.DomainEnd);
            await Assert.That(new ParameterInterval(arc.SphereParameters.DomainStart, arc.SphereParameters.DomainEnd)).IsEqualTo(range);
            await Assert.That(new ParameterInterval(arc.RadialParameters.DomainStart, arc.RadialParameters.DomainEnd)).IsEqualTo(range);
            await Assert.That(arc.SphereLiftDeviationBound).IsLessThanOrEqualTo(Tolerance);
            await Assert.That(arc.RadialLiftDeviationBound).IsLessThanOrEqualTo(Tolerance);
            for (var i = 0; i <= 128; i++)
            {
                var t = range.Evaluate(i / 128d);
                var p = arc.Curve.Evaluate(t);
                var a = arc.SphereParameters.Evaluate(t);
                var b = arc.RadialParameters.Evaluate(t);
                await CheckLift(hit.Sphere, new(a.X, a.Y), p, arc.SphereLiftDeviationBound);
                await CheckLift(hit.Radial, new(b.X, b.Y), p, arc.RadialLiftDeviationBound);
            }
        }
    }

    private static async Task CheckPoint(SphereRadialIntersection hit, SurfaceIntersectionSample sample)
    {
        await CheckLift(hit.Sphere, sample.FirstParameters, sample.Point, Tolerance);
        await CheckLift(hit.Radial, sample.SecondParameters, sample.Point, Tolerance);
    }

    private static async Task CheckLift(SurfaceSplineForm form, Point2d uv, Point3d point, double bound)
    {
        var inside = form.ModeledDomain.Clamp(uv);
        await Close(double.Hypot(uv.X - inside.X, uv.Y - inside.Y), 0, 1e-11);
        await Close(form.Spline.Evaluate(inside.X, inside.Y).OffsetFrom(point).Length, 0, bound + 1e-11);
    }

    private static double ClosestGap(SphereRadialIntersectionArc[] arcs, Point3d point) =>
        arcs.Select(arc => arc.Curve.SolvePoint(point, new(SingleResult: true)).Single().Distance)
            .DefaultIfEmpty(double.PositiveInfinity).Min();

    private static async Task Close(double actual, double expected, double tolerance) =>
        await Assert.That(Math.Abs(actual - expected)).IsLessThanOrEqualTo(tolerance);

    private static double Degrees(double degrees) => degrees * (Math.PI / 180);
}
