namespace TedToolkit.Geometry.Tests.SurfaceIntersectionsTests;

internal sealed class IntersectSphereTorusTests
{
    private const double Tolerance = 1e-6;
    private static readonly Bounds2d WholeSphere = new(0, -Math.PI / 2, Math.Tau, Math.PI / 2);
    private static readonly Bounds2d WholeTorus = new(0, 0, Math.Tau, Math.Tau);
    private static readonly TorusSurface3d Ring = new(Frame3d.Identity, 4, 1);
    private static readonly Vector3d Y = new(0, 1, 0);
    private static readonly Vector3d Z = new(0, 0, 1);

    /// <summary>Checks physical sections and tangency classifications against pinned SolidCore observations.</summary>
    [Test]
    [Arguments("central-two-rings", 2)]
    [Arguments("axial-two-rings", 2)]
    [Arguments("coaxial-gap", 0)]
    [Arguments("outer-tangent-ring", 1)]
    [Arguments("offset-tube-loop", 2)]
    [Arguments("offset-larger-loop", 1)]
    [Arguments("offset-trimmed-window", 1)]
    public async Task Should_match_native_sphere_torus_sections(string fixture, int components)
    {
        var (major, minor, center, radius, tilted) = fixture switch
        {
            "axial-two-rings" => (4d, 1d, new Point3d(0, 0, 1.5), 4.3, true),
            "coaxial-gap" => (4d, 1d, default(Point3d), 2.2, false),
            "outer-tangent-ring" => (4d, 1d, default(Point3d), 5d, false),
            "offset-tube-loop" => (4d, 1d, new Point3d(4, 0, 0), 1.5, false),
            "offset-larger-loop" => (4d, 1d, new Point3d(5.8, 0, .3), 2.2, true),
            "offset-trimmed-window" => (4d, 1d, new Point3d(4, 0, 0), 1.5, true),
            _ => (4d, 1d, default(Point3d), 4d, false),
        };
        var frame = Frame3d.Identity.Translate(center.OffsetFrom(default));
        if (tilted)
            await Assert.That(Frame3d.TryCreate(center, Z, Y, out frame)).IsTrue();
        var sphere = new SphereSurface3d(frame, radius);
        var torus = new TorusFaceLabel(Frame3d.Identity, major, minor, 0);
        var domain = fixture == "offset-trimmed-window" ? new Bounds2d(0, Degrees(20), Degrees(55), Degrees(240)) : WholeTorus;
        var hit = SurfaceIntersections.IntersectSphereTorus(sphere, WholeSphere, torus, domain);
        var curves = hit.Curves.ToArray();
        var points = hit.Points.ToArray();
        var native = await SolidCoreReference.ReadObservations("surface_sections", "TEDTOOLKIT_SURFACE_SECTIONS_SOLIDCORE_REFERENCE");
        var key = $"sphere-torus-{fixture}";
        await Assert.That(points.Length).IsEqualTo((int)native[key][1]);
        await Assert.That(CountComponents(curves)).IsEqualTo(components);
        await Assert.That(curves.Count(curve => curve.IsTangent)).IsEqualTo((int)native[key][2]);
        for (var i = 0; i < (int)(native[key][0] + native[key][1]); i++)
        {
            var sample = native[$"{key}-{i}"];
            for (var j = 1; j < sample.Length; j += 3)
            {
                var point = new Point3d(sample[j], sample[j + 1], sample[j + 2]);
                var gap = sample[0] == 2 ? points.Single().Point.OffsetFrom(point).Length : ClosestGap(curves, point);
                await Close(gap, 0, sample[0] == 2 ? Tolerance : 4e-5);
            }
        }
        if (center.X != 0)
            await CheckIndependentSweepRoots(hit, sphere, WholeSphere, torus, domain);
        await CheckLifts(hit);
    }

    [Test]
    [Arguments("central-two-rings", 4d, 1d, 4d, false)]
    [Arguments("central-two-rings", 4d, 1d, 4d, true)]
    [Arguments("outer-tangent-ring", 4d, 1d, 5d, false)]
    [Arguments("coaxial-gap", 4d, 1d, 2.2, false)]
    [Arguments("spindle-inner-rings", 1d, 2d, 1.5, false)]
    [Arguments("spindle-inner-rings", 1d, 2d, 1.5, true)]
    public async Task Should_intersect_the_paired_native_coaxial_generators(string name, double major, double minor,
        double radius, bool placed)
    {
        const double tolerance = 1e-5;
        var frame = Frame3d.Identity;
        if (placed)
            await Assert.That(Frame3d.TryCreateFromStep(new(13, -7, 2), new(.48, -.36, .8), new(.6, .8, 0),
                out frame)).IsTrue();

        var sphere = new SphereSurface3d(frame, radius);
        var torus = new TorusFaceLabel(frame, major, minor, 0);
        var hit = SurfaceIntersections.IntersectSphereTorus(sphere, WholeSphere, torus, WholeTorus, tolerance);
        var native = await SolidCoreReference.ReadObservations("sphere_torus_coaxial_generators",
            "TEDTOOLKIT_SPHERE_TORUS_COAXIAL_GENERATORS_REFERENCE");
        var key = $"sphere-torus-{name}";
        var curves = hit.Curves.ToArray();
        await Assert.That(CountComponents(curves)).IsEqualTo((int)native[key][0]);
        await Assert.That(hit.Points.Length).IsEqualTo((int)native[key][1]);
        await Assert.That(curves.Count(piece => piece.IsTangent)).IsEqualTo((int)native[key][2]);

        var lastIndex = -1;
        for (var i = 0; i < (int)native[key][0]; i++)
        {
            var row = native[$"{key}-{i}"];
            var sample = frame.ToWorld(new Point3d(row[1], row[2], row[3]));
            var index = Array.FindIndex(curves, piece => ClosestGap([piece], sample) <= tolerance);
            await Assert.That(index).IsGreaterThan(lastIndex);
            lastIndex = index;
            for (var j = 1; j < row.Length; j += 3)
                await Close(ClosestGap(curves, frame.ToWorld(new Point3d(row[j], row[j + 1], row[j + 2]))), 0, tolerance);
        }
        await CheckLifts(hit, tolerance);
    }

    /// <summary>Preserves the exact tangent circle clipped by both angular domains.</summary>
    [Test]
    public async Task Should_clip_a_coaxial_tangent_ring_to_both_domains()
    {
        var sphere = new SphereSurface3d(Frame3d.Identity, 5);
        var domain = new Bounds2d(.3, -.4, .9, .4);
        var torusDomain = new Bounds2d(.5, -.2, 1.1, .2);
        var hit = SurfaceIntersections.IntersectSphereTorus(sphere, domain, Ring, torusDomain);
        var arc = hit.Curves.ToArray().Single();
        await Assert.That(arc.IsTangent).IsTrue();
        await Assert.That(arc.Curve.Degree).IsEqualTo(2);
        await Close(arc.Curve.GetArcLength(relativeTolerance: 1e-10), 2, 1e-9);
        await Close(arc.Curve.ControlPoints[0].OffsetFrom(Ring.Evaluate(.5, 0)).Length, 0, 1e-9);
        await Close(arc.Curve.ControlPoints[^1].OffsetFrom(Ring.Evaluate(.9, 0)).Length, 0, 1e-9);
        await CheckLifts(hit);
    }

    /// <summary>Distinguishes two nearby non-tangent rings from the limiting tangent ring.</summary>
    [Test]
    public async Task Should_keep_two_rings_near_outer_tangency()
    {
        const double tolerance = 1e-8;
        var radius = 5 - 1e-12;
        var hit = SurfaceIntersections.IntersectSphereTorus(new(Frame3d.Identity, radius), WholeSphere, Ring, WholeTorus, tolerance);
        var rings = hit.Curves.ToArray().OrderBy(arc => arc.Curve.ControlPoints[0].Z).ToArray();
        await Assert.That(rings.Length).IsEqualTo(2);
        await Assert.That(rings.Any(arc => arc.IsTangent)).IsFalse();
        var inset = (5 - radius) * (5 + radius) / 8;
        var height = Math.Sqrt(inset * (2 - inset));
        await Close(rings[0].Curve.ControlPoints[0].Z, -height, 1e-10);
        await Close(rings[1].Curve.ControlPoints[0].Z, height, 1e-10);
        await CheckLifts(hit, tolerance);
    }

    /// <summary>Preserves an exact meridian when the two circles in a sweep plane agree.</summary>
    [Test]
    [Arguments(4d, 1d, 1, true)]
    [Arguments(5d, 10d, 2, false)]
    public async Task Should_keep_exact_meridians(double offset, double radiusSquared, int meridians, bool tangent)
    {
        var sphere = new SphereSurface3d(Frame3d.Identity.Translate(new(offset, 0, 0)), Math.Sqrt(radiusSquared));
        var hit = SurfaceIntersections.IntersectSphereTorus(sphere, WholeSphere, Ring, WholeTorus);
        var curves = hit.Curves.ToArray();
        await Assert.That(hit.Points.Length).IsEqualTo(0);
        await Assert.That(CountComponents(curves)).IsEqualTo(meridians);
        await Close(curves.Sum(arc => arc.Curve.GetArcLength(relativeTolerance: 1e-10)), meridians * Math.Tau, 1e-8);
        foreach (var piece in curves)
        {
            await Assert.That(piece.Curve.Degree).IsEqualTo(2);
            await Assert.That(piece.IsTangent).IsEqualTo(tangent);
        }
        await CheckLifts(hit);
    }

    /// <summary>Preserves the loop formed by a small axial displacement from an exact tangent meridian.</summary>
    [Test]
    [Arguments(1e-5)]
    [Arguments(1e-8)]
    public async Task Should_keep_the_loop_near_a_tangent_meridian(double height)
    {
        var sphere = new SphereSurface3d(Frame3d.Identity.Translate(new(4, 0, height)), 1);
        var hit = SurfaceIntersections.IntersectSphereTorus(sphere, WholeSphere, Ring, WholeTorus);
        var curves = hit.Curves.ToArray();
        await Assert.That(CountComponents(curves)).IsEqualTo(1);
        await Assert.That(hit.Points.Length).IsEqualTo(0);
        await Assert.That(curves.Any(arc => arc.IsTangent)).IsFalse();
        var cosine = Math.Sqrt(1 - .25 * height * height);
        await Close(ClosestGap(curves, new(4 + cosine, 0, height / 2)), 0, Tolerance);
        await Close(ClosestGap(curves, new(4 - cosine, 0, height / 2)), 0, Tolerance);
        await Close(curves.Sum(arc => arc.Curve.GetArcLength(relativeTolerance: 1e-5)), Math.Tau, 1e-3);
        await CheckLifts(hit);
    }

    /// <summary>Emits one point at a supporting off-axis contact.</summary>
    [Test]
    public async Task Should_return_an_isolated_off_axis_contact()
    {
        var sphere = new SphereSurface3d(Frame3d.Identity.Translate(new(7, 0, 0)), 2);
        var hit = SurfaceIntersections.IntersectSphereTorus(sphere, WholeSphere, Ring, WholeTorus);
        await Assert.That(hit.Curves.Length).IsEqualTo(0);
        await Close(hit.Points.ToArray().Single().Point.OffsetFrom(new(5, 0, 0)).Length, 0, 1e-9);
        await CheckLifts(hit);
    }

    /// <summary>Attaches shared spindle poles to adjacent curves without adding isolated copies.</summary>
    [Test]
    [Arguments(0d, true)]
    [Arguments(.4, false)]
    public async Task Should_keep_spindle_poles_on_their_sections(double elevation, bool both)
    {
        var height = Math.Sqrt(3);
        var sphere = new SphereSurface3d(Frame3d.Identity.Translate(new(2, 0, elevation)), double.Hypot(2, height - elevation));
        var torus = new TorusFaceLabel(Frame3d.Identity, 1, 2, 0);
        var hit = SurfaceIntersections.IntersectSphereTorus(sphere, WholeSphere, torus, WholeTorus);
        var curves = hit.Curves.ToArray();
        await Assert.That(hit.Points.Length).IsEqualTo(0);
        await Assert.That(CountEnds(curves, new(0, 0, height))).IsGreaterThanOrEqualTo(2);
        if (both)
            await Assert.That(CountEnds(curves, new(0, 0, -height))).IsGreaterThanOrEqualTo(2);
        await CheckLifts(hit);
    }

    /// <summary>Retains both separate contacts when a tiny sphere cuts the collapsed radius of a horn.</summary>
    [Test]
    public async Task Should_keep_two_small_sections_near_a_horn_pole()
    {
        const double radius = 1e-8;
        const double tolerance = 1e-10;
        var hit = SurfaceIntersections.IntersectSphereTorus(new(Frame3d.Identity, radius), WholeSphere,
            new TorusFaceLabel(Frame3d.Identity, 2, 2, 0), WholeTorus, tolerance);
        var points = hit.Points.ToArray().OrderBy(sample => sample.Point.Z).ToArray();
        await Assert.That(hit.Curves.Length).IsEqualTo(0);
        await Assert.That(points.Length).IsEqualTo(2);
        await Close(points[0].Point.Z, -radius, 2e-14);
        await Close(points[1].Point.Z, radius, 2e-14);
        await CheckLifts(hit, tolerance);
    }

    /// <summary>Preserves the two limiting longitudes where a traced intersection passes through the sphere pole.</summary>
    [Test]
    public async Task Should_split_a_general_section_at_the_sphere_pole()
    {
        const double cosine = .96875;
        var y = 5 * Math.Sqrt(1 - cosine * cosine);
        var pole = new Point3d(5 * cosine, y, 0);
        await Assert.That(Frame3d.TryCreateFromStep(new(4, 0, 0), new(pole.X - 4, y, 0), Z, out var frame)).IsTrue();
        var sphere = new SphereSurface3d(frame, 1.5);
        var bounds = new Bounds2d(.07, .25, Math.Tau + .07, Math.Tau + .25);
        var hit = SurfaceIntersections.IntersectSphereTorus(sphere, WholeSphere, Ring, bounds);
        var coordinates = hit.Curves.ToArray().SelectMany(piece => new[] { piece.Curve.DomainStart, piece.Curve.DomainEnd }
            .Where(t => piece.Curve.Evaluate(t).OffsetFrom(pole).Length <= 1e-8)
            .Select(t => piece.SphereParameters.Evaluate(t))).ToArray();
        await Assert.That(coordinates.Length).IsEqualTo(2);
        await Close(Math.Abs(coordinates[0].X - coordinates[1].X), 2, 1e-9);
        foreach (var sample in coordinates)
            await Close(sample.Y, hit.Sphere.ModeledDomain.V.Max, 1e-10);
        await CheckLifts(hit);
    }

    private static async Task CheckIndependentSweepRoots(SphereTorusIntersection hit, SphereSurface3d sphere, Bounds2d sphereDomain,
        TorusFaceLabel torus, Bounds2d domain)
    {
        var curves = hit.Curves.ToArray();
        var center = torus.Frame.ToLocal(sphere.Frame.Origin);
        var offset = double.Hypot(center.X, center.Y);
        var azimuth = Math.Atan2(center.Y, center.X);
        for (var i = 0; i < 80; i++)
        {
            var tube = domain.V.Evaluate((i + .39) / 80);
            var (sin, cos) = Math.SinCos(tube + torus.TubeStartRadians);
            var radius = torus.MajorRadius + torus.MinorRadius * cos;
            var height = torus.MinorRadius * sin;
            if (Math.Abs(radius) <= 1e-12)
                continue;
            var axial = height - center.Z;
            var equation = (radius * radius + axial * axial + offset * offset - sphere.Radius * sphere.Radius) / (2 * radius * offset);
            if (Math.Abs(equation) > 1)
                continue;
            var opening = Math.Acos(equation);
            foreach (var sweep in new[] { azimuth - opening, azimuth + opening })
            {
                var angle = Turn(sweep - domain.Min.X);
                if (angle > domain.Width)
                    continue;
                var point = torus.Frame.ToWorld(new Point3d(radius * Math.Cos(sweep), radius * Math.Sin(sweep), height));
                var p = sphere.Frame.ToLocal(point);
                if (Turn(Math.Atan2(p.Y, p.X) - sphereDomain.Min.X) > sphereDomain.Width ||
                    !sphereDomain.V.Contains(Math.Atan2(p.Z, double.Hypot(p.X, p.Y))))
                    continue;
                var u = ConicSplineForm.ParameterAtAngle(angle);
                if (!curves.Any(curve => GapAtAngle(curve, u, point) <= Tolerance))
                    await Close(ClosestGap(curves, point), 0, Tolerance);
            }
        }
    }

    private static double GapAtAngle(SphereTorusIntersectionCurve curve, double u, Point3d point)
    {
        var trim = curve.TorusParameters;
        var lo = trim.DomainStart;
        var hi = trim.DomainEnd;
        if (!new ParameterInterval(trim.Evaluate(lo).X, trim.Evaluate(hi).X).Contains(u, 1e-10))
            return double.PositiveInfinity;
        for (var i = 0; i < 39; i++)
        {
            var mid = lo + (hi - lo) / 2;
            if (trim.Evaluate(mid).X < u)
                lo = mid;
            else
                hi = mid;
        }
        return curve.Curve.Evaluate(lo + (hi - lo) / 2).OffsetFrom(point).Length;
    }

    private static int CountEnds(SphereTorusIntersectionCurve[] curves, Point3d point) =>
        curves.Sum(arc => (arc.Curve.ControlPoints[0].OffsetFrom(point).Length <= 1e-8 ? 1 : 0) +
            (arc.Curve.ControlPoints[^1].OffsetFrom(point).Length <= 1e-8 ? 1 : 0));

    private static int CountComponents(SphereTorusIntersectionCurve[] curves)
    {
        var remaining = curves.ToList();
        var count = 0;
        while (remaining.Count > 0)
        {
            var queue = new Queue<SphereTorusIntersectionCurve>();
            queue.Enqueue(remaining[^1]);
            remaining.RemoveAt(remaining.Count - 1);
            count++;
            while (queue.TryDequeue(out var arc))
            {
                var a = arc.Curve.ControlPoints[0];
                var b = arc.Curve.ControlPoints[^1];
                foreach (var piece in remaining.Where(piece => HasEnd(piece, a) || HasEnd(piece, b)).ToArray())
                {
                    remaining.Remove(piece);
                    queue.Enqueue(piece);
                }
            }
        }
        return count;

        static bool HasEnd(SphereTorusIntersectionCurve arc, Point3d point) =>
            arc.Curve.ControlPoints[0].OffsetFrom(point).Length <= 1e-8 ||
            arc.Curve.ControlPoints[^1].OffsetFrom(point).Length <= 1e-8;
    }

    private static async Task CheckLifts(SphereTorusIntersection hit, double tolerance = Tolerance)
    {
        foreach (var point in hit.Points.ToArray())
        {
            await CheckLift(hit.Sphere, point.FirstParameters, point.Point, tolerance);
            await CheckLift(hit.Torus, point.SecondParameters, point.Point, tolerance);
        }
        foreach (var arc in hit.Curves.ToArray())
        {
            var range = new ParameterInterval(arc.Curve.DomainStart, arc.Curve.DomainEnd);
            await Assert.That(new ParameterInterval(arc.SphereParameters.DomainStart, arc.SphereParameters.DomainEnd)).IsEqualTo(range);
            await Assert.That(new ParameterInterval(arc.TorusParameters.DomainStart, arc.TorusParameters.DomainEnd)).IsEqualTo(range);
            await Assert.That(arc.SphereLiftDeviationBound).IsLessThanOrEqualTo(tolerance);
            await Assert.That(arc.TorusLiftDeviationBound).IsLessThanOrEqualTo(tolerance);
            for (var i = 0; i <= 128; i++)
            {
                var t = range.Evaluate(i / 128d);
                var point = arc.Curve.Evaluate(t);
                var a = arc.SphereParameters.Evaluate(t);
                var b = arc.TorusParameters.Evaluate(t);
                await CheckLift(hit.Sphere, new(a.X, a.Y), point, arc.SphereLiftDeviationBound);
                await CheckLift(hit.Torus, new(b.X, b.Y), point, arc.TorusLiftDeviationBound);
            }
        }
    }

    private static async Task CheckLift(SurfaceSplineForm form, Point2d uv, Point3d point, double bound)
    {
        var sample = form.ModeledDomain.Clamp(uv);
        await Close(double.Hypot(sample.X - uv.X, sample.Y - uv.Y), 0, 1e-11);
        await Close(form.Spline.Evaluate(sample.X, sample.Y).OffsetFrom(point).Length, 0, bound + 1e-11);
    }

    private static double ClosestGap(SphereTorusIntersectionCurve[] curves, Point3d point) =>
        curves.Select(piece => piece.Curve.SolvePoint(point, new(SingleResult: true)).Single().Distance)
            .DefaultIfEmpty(double.PositiveInfinity).Min();

    private static async Task Close(double actual, double expected, double tolerance) =>
        await Assert.That(Math.Abs(actual - expected)).IsLessThanOrEqualTo(tolerance);

    private static double Degrees(double value) => value * (Math.PI / 180);
    private static double Turn(double angle) => (angle % Math.Tau + Math.Tau) % Math.Tau;
}
