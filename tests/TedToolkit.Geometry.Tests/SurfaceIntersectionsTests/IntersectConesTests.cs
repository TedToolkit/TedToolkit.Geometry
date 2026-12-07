namespace TedToolkit.Geometry.Tests.SurfaceIntersectionsTests;

internal sealed class IntersectConesTests
{
    private const double Tolerance = 1e-6;
    private static readonly Bounds2d Whole = new(0, 0, Math.Tau, 12);
    private static readonly Vector3d X = new(1, 0, 0);
    private static readonly Vector3d Y = new(0, 1, 0);
    private static readonly Vector3d Z = new(0, 0, 1);
    private static readonly Vector3d Slanted = new(.8, 0, .6);

    private readonly record struct RadialFixture(Frame3d Frame, double Radius, double Slope, Bounds2d Domain)
    {
        public ConeSurface3d Cone => new(Frame, Radius, Math.Atan(Slope));
        public CylinderSurface3d Cylinder => new(Frame, Radius);
    }

    /// <summary>Checks the bounded locus and connected components against fixed SolidCore scenes.</summary>
    [Test]
    [Arguments("parallel-cylinder-cone", 1)]
    [Arguments("parallel-opposed-cones", 1)]
    [Arguments("parallel-trim-window", 0)]
    [Arguments("parallel-contained", 0)]
    [Arguments("skew-cylinder-cone", 1)]
    [Arguments("skew-two-cones", 1)]
    [Arguments("apex-generators", 1)]
    [Arguments("apex-only", 0)]
    public async Task Should_match_native_noncoaxial_sections(string fixture, int components)
    {
        var (axis, origin, a0, a1, b0, b1, d1, d2) = fixture switch
        {
            "parallel-opposed-cones" => (Z, new Point3d(.7, 0, 0), 1d, 4d, 4d, 1d, Whole, Whole),
            "parallel-trim-window" => (Z, new Point3d(1.6, 0, 0), 1d, 4d, 2d, 2d, new Bounds2d(0, 2, Degrees(95), 9),
                new Bounds2d(Degrees(35), 4, Degrees(165), 10)),
            "parallel-contained" => (Z, new Point3d(.4, 0, 0), 1d, 2d, 4d, 5d, Whole, Whole),
            "skew-cylinder-cone" => (Slanted, new Point3d(-4.8, 1, 2.4), 2d, 2d, 1d, 3d, Whole, Whole),
            "skew-two-cones" => (Slanted, new Point3d(-4.8, .8, 2.4), 1d, 3d, 3d, 1d, Whole, Whole),
            "apex-generators" => (new Vector3d(Math.Sqrt(3) / 2, 0, .5), default(Point3d), 0d, 12d, 0d, 12d, Whole, Whole),
            "apex-only" => (X, default(Point3d), 0d, 3.6, 0d, 4.2, Whole, Whole),
            _ => (Z, new Point3d(1.6, 0, 0), 1d, 4d, 2d, 2d, Whole, Whole),
        };
        var first = new RadialFixture(Frame3d.Identity, a0, (a1 - a0) / 12, d1);
        var second = new RadialFixture(Frame(origin, axis, Y), b0, (b1 - b0) / 12, d2);
        var hit = Intersect(first, second);
        var curves = hit.Curves.ToArray();
        var points = hit.Points.ToArray();
        var native = await SolidCoreReference.ReadObservations("surface_sections", "TEDTOOLKIT_SURFACE_SECTIONS_SOLIDCORE_REFERENCE");
        var key = $"cone-pair-{fixture}";
        await Assert.That(hit.SupportingSurfacesCoincident).IsFalse();
        await Assert.That(hit.Overlaps.Length).IsEqualTo(0);
        await Assert.That(points.Length).IsEqualTo((int)native[key][1]);
        await Assert.That(CountComponents(curves)).IsEqualTo(components);
        if (fixture == "apex-generators")
        {
            await Assert.That(curves.Length).IsEqualTo(2);
            foreach (var curve in curves)
                await Assert.That(curve.Curve.Degree).IsEqualTo(1);
        }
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
        await CheckLifts(hit);
        if (!fixture.StartsWith("apex-", StringComparison.Ordinal))
            await CheckGeneratorRoots(hit, first, second);
    }

    /// <summary>Preserves the single tangent generator of two nappes with a common apex.</summary>
    [Test]
    public async Task Should_keep_the_common_apex_tangent_generator()
    {
        var first = new RadialFixture(Frame3d.Identity, 0, 1, new(0, 3, Math.Tau, 9));
        var second = new RadialFixture(Frame(default, X, Y), 0, 1, new(0, 4, Math.Tau, 6));
        var hit = Intersect(first, second);
        var line = hit.Curves.ToArray().Single();
        await Assert.That(line.IsTangent).IsTrue();
        await Assert.That(line.Curve.Degree).IsEqualTo(1);
        await Close(line.Curve.ControlPoints[0].OffsetFrom(new(4, 0, 4)).Length, 0, 1e-10);
        await Close(line.Curve.ControlPoints[^1].OffsetFrom(new(6, 0, 6)).Length, 0, 1e-10);
        await Assert.That(hit.Points.Length).IsEqualTo(0);
        await CheckLifts(hit);
    }

    /// <summary>Retains a complete generator and any remaining curved component of the same intersection.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_keep_a_full_generator_alongside_the_other_solutions(bool tangent)
    {
        var first = new RadialFixture(Frame3d.Identity, 0, .5, Whole);
        var origin = tangent ? new Point3d(2 / Math.Sqrt(1.25), 0, -1 / Math.Sqrt(1.25)) : new(0, 2, 0);
        var second = new RadialFixture(Frame(origin, new(.5, 0, 1), tangent ? Y : Y.Scale(-1)), 2, 0, Whole);
        var hit = Intersect(first, second);
        var curves = hit.Curves.ToArray();
        await Assert.That(curves.Length).IsEqualTo(tangent ? 1 : 2);
        var line = curves.Single(piece => piece.Curve.Degree == 1);
        await Assert.That(line.IsTangent).IsEqualTo(tangent);
        await Close(line.Curve.ControlPoints[0].OffsetFrom(default).Length, 0, 1e-10);
        var h = 12 / Math.Sqrt(1.25);
        await Close(line.Curve.ControlPoints[^1].OffsetFrom(new(.5 * h, 0, h)).Length, 0, 1e-10);
        await Assert.That(hit.Points.Length).IsEqualTo(0);
        await CheckLifts(hit);
        await CheckGeneratorRoots(hit, first, second);
    }

    /// <summary>Checks the two limiting azimuths of a curved intersection passing through the second support's apex.</summary>
    [Test]
    public async Task Should_split_the_trace_at_the_second_cone_apex()
    {
        var cylinder = new RadialFixture(Frame3d.Identity.Translate(new(2, 0, 0)), 2, 0, Whole);
        var cone = new RadialFixture(Frame3d.Identity, 0, .5, Whole);
        var hit = Intersect(cylinder, cone);
        await Assert.That(hit.Points.Length).IsEqualTo(0);
        var curves = hit.Curves.ToArray();
        await Assert.That(CountComponents(curves)).IsEqualTo(1);
        var atApex = curves.SelectMany(piece => new[] { piece.Curve.DomainStart, piece.Curve.DomainEnd }
            .Where(t => piece.Curve.Evaluate(t).OffsetFrom(default).Length <= 1e-8)
            .Select(t => piece.SecondParameters.Evaluate(t))).ToArray();
        await Assert.That(atApex.Length).IsEqualTo(2);
        await Close(Math.Abs(atApex[0].X - atApex[1].X), 2, 1e-9);
        foreach (var uv in atApex)
            await Close(uv.Y, 0, 1e-9);
        await CheckLifts(hit);
        await CheckGeneratorRoots(hit, cylinder, cone);
    }

    /// <summary>Keeps the line and curved branch through an apex on the first cone's flank in either input order.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_keep_the_branch_at_an_apex_on_a_shared_generator(bool swap)
    {
        var first = new RadialFixture(Frame3d.Identity, 0, .5, Whole);
        var cosine = .8 / Math.Sqrt(1.25);
        var second = new RadialFixture(Frame(new(1, 0, 2), new(0, .6, .8), X), 0,
            Math.Sqrt(1 - cosine * cosine) / cosine, Whole);
        var hit = swap ? Intersect(second, first) : Intersect(first, second);
        var curves = hit.Curves.ToArray();
        await Assert.That(curves.Length).IsEqualTo(2);
        await Assert.That(hit.Points.Length).IsEqualTo(0);
        var line = curves.Single(piece => piece.Curve.Degree == 1);
        await Close(line.Curve.ControlPoints[0].OffsetFrom(new(1, 0, 2)).Length, 0, 1e-9);
        await Close(line.Curve.ControlPoints[^1].OffsetFrom(new(6, 0, 12)).Length, 0, 1e-9);
        await Assert.That(CountComponents(curves)).IsEqualTo(1);
        await CheckLifts(hit);
    }

    /// <summary>Retains the two isolated transverse contacts at a shared axial trim end.</summary>
    [Test]
    public async Task Should_keep_two_contacts_when_the_axial_windows_only_touch()
    {
        var first = new RadialFixture(Frame3d.Identity, 1, .25, new(0, 0, Math.Tau, 4));
        var second = new RadialFixture(Frame3d.Identity.Translate(new(1.6, 0, 0)), 2, 0, new(0, 4, Math.Tau, 8));
        var hit = Intersect(first, second);
        await Assert.That(hit.Curves.Length).IsEqualTo(0);
        var points = hit.Points.ToArray();
        await Assert.That(points.Length).IsEqualTo(2);
        foreach (var sample in points)
        {
            await Close(sample.Point.X, .8, 1e-9);
            await Close(Math.Abs(sample.Point.Y), Math.Sqrt(4 - .64), 1e-9);
            await Close(sample.Point.Z, 4, 1e-9);
        }
        await CheckLifts(hit);
    }

    private static async Task CheckGeneratorRoots(RadialSurfaceIntersection hit, RadialFixture first, RadialFixture second)
    {
        var curves = hit.Curves.ToArray();
        var baseHeight = first.Domain.V.Midpoint;
        for (var i = 0; i < 96; i++)
        {
            var angle = first.Domain.U.Evaluate((i + .39) / 96);
            var (sin, cos) = Math.SinCos(angle);
            var r = first.Radius + first.Slope * baseHeight;
            var point = first.Frame.ToWorld(new Point3d(r * cos, r * sin, baseHeight));
            var axis = first.Frame.ToWorld(new Vector3d(first.Slope * cos, first.Slope * sin, 1));
            var local = second.Frame.ToLocal(point);
            var step = second.Frame.ToLocal(axis);
            var radial = second.Radius + second.Slope * local.Z;
            var dr = second.Slope * step.Z;
            var a = step.X * step.X + step.Y * step.Y - dr * dr;
            var b = local.X * step.X + local.Y * step.Y - radial * dr;
            var c = local.X * local.X + local.Y * local.Y - radial * radial;
            foreach (var root in Roots(a, b, c))
            {
                var height = baseHeight + root;
                if (!first.Domain.V.Contains(height) || first.Radius + first.Slope * height <= 1e-10)
                    continue;
                var sample = point.Along(axis, root);
                var other = second.Frame.ToLocal(sample);
                var longitude = (Math.Atan2(other.Y, other.X) - second.Domain.Min.X + Math.Tau) % Math.Tau;
                if (!second.Domain.V.Contains(other.Z) || longitude > second.Domain.Width ||
                    second.Radius + second.Slope * other.Z <= 1e-10)
                    continue;
                var u = ConicSplineForm.ParameterAtAngle(angle - first.Domain.Min.X);
                if (!curves.Any(curve => GapAtAngle(curve, u, sample) <= Tolerance))
                    await Close(ClosestGap(curves, sample), 0, Tolerance);
            }
        }

        static IEnumerable<double> Roots(double a, double b, double c)
        {
            if (Math.Abs(a) <= 1e-13)
            {
                if (b != 0)
                    yield return -.5 * c / b;
                yield break;
            }
            var discriminant = Math.FusedMultiplyAdd(b, b, -a * c);
            if (discriminant < 0)
                yield break;
            var q = -b - Math.CopySign(Math.Sqrt(discriminant), b);
            yield return q / a;
            if (q != 0)
                yield return c / q;
        }
    }

    private static double GapAtAngle(RadialSurfaceIntersectionCurve curve, double u, Point3d point)
    {
        var trim = curve.FirstParameters;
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
        return curve.Curve.Evaluate(lo + (hi - lo) / 2).OffsetFrom(point).Length;
    }

    private static int CountComponents(RadialSurfaceIntersectionCurve[] source)
    {
        var remaining = source.ToList();
        var count = 0;
        while (remaining.Count > 0)
        {
            var queue = new Queue<RadialSurfaceIntersectionCurve>();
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

        static bool HasEnd(RadialSurfaceIntersectionCurve arc, Point3d point) =>
            arc.Curve.ControlPoints[0].OffsetFrom(point).Length <= 1e-8 ||
            arc.Curve.ControlPoints[^1].OffsetFrom(point).Length <= 1e-8;
    }

    private static async Task CheckLifts(RadialSurfaceIntersection hit)
    {
        foreach (var point in hit.Points.ToArray())
        {
            await CheckLift(hit.FirstSurface, point.FirstParameters, point.Point, Tolerance);
            await CheckLift(hit.SecondSurface, point.SecondParameters, point.Point, Tolerance);
        }
        foreach (var piece in hit.Curves.ToArray())
        {
            var interval = new ParameterInterval(piece.Curve.DomainStart, piece.Curve.DomainEnd);
            await Assert.That(new ParameterInterval(piece.FirstParameters.DomainStart, piece.FirstParameters.DomainEnd)).IsEqualTo(interval);
            await Assert.That(new ParameterInterval(piece.SecondParameters.DomainStart, piece.SecondParameters.DomainEnd)).IsEqualTo(interval);
            await Assert.That(piece.LiftDeviationBound).IsLessThanOrEqualTo(Tolerance);
            for (var i = 0; i <= 128; i++)
            {
                var t = interval.Evaluate(i / 128d);
                var point = piece.Curve.Evaluate(t);
                var a = piece.FirstParameters.Evaluate(t);
                var b = piece.SecondParameters.Evaluate(t);
                await CheckLift(hit.FirstSurface, new(a.X, a.Y), point, piece.LiftDeviationBound);
                await CheckLift(hit.SecondSurface, new(b.X, b.Y), point, piece.LiftDeviationBound);
            }
        }
    }

    private static async Task CheckLift(SurfaceSplineForm form, Point2d parameters, Point3d point, double bound)
    {
        var inside = form.ModeledDomain.Clamp(parameters);
        await Close(double.Hypot(inside.X - parameters.X, inside.Y - parameters.Y), 0, 1e-11);
        await Close(form.Spline.Evaluate(inside.X, inside.Y).OffsetFrom(point).Length, 0, bound + 1e-11);
    }

    private static RadialSurfaceIntersection Intersect(RadialFixture a, RadialFixture b) =>
        a.Slope == 0 ? SurfaceIntersections.IntersectCylinderCone(a.Cylinder, a.Domain, b.Cone, b.Domain) :
        b.Slope == 0 ? SurfaceIntersections.IntersectConeCylinder(a.Cone, a.Domain, b.Cylinder, b.Domain) :
        SurfaceIntersections.IntersectCones(a.Cone, a.Domain, b.Cone, b.Domain);

    private static Frame3d Frame(Point3d origin, Vector3d axis, Vector3d seam) =>
        Frame3d.TryCreateFromStep(origin, axis, seam, out var frame) ? frame : throw new InvalidOperationException("Invalid test frame.");

    private static double ClosestGap(RadialSurfaceIntersectionCurve[] curves, Point3d point) =>
        curves.Select(piece => piece.Curve.SolvePoint(point, new(SingleResult: true)).Single().Distance)
            .DefaultIfEmpty(double.PositiveInfinity).Min();

    private static async Task Close(double actual, double expected, double tolerance) =>
        await Assert.That(Math.Abs(actual - expected)).IsLessThanOrEqualTo(tolerance);

    private static double Degrees(double value) => value * (Math.PI / 180);
}
