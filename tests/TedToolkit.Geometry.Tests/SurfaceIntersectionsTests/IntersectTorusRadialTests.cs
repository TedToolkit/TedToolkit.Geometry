namespace TedToolkit.Geometry.Tests.SurfaceIntersectionsTests;

internal sealed class IntersectTorusRadialTests
{
    private const double Tolerance = 1e-6;
    private static readonly Bounds2d FullTorus = new(0, 0, Math.Tau, Math.Tau);
    private static readonly Bounds2d FullRadial = new(0, 0, Math.Tau, 12);
    private static readonly Vector3d X = new(1, 0, 0);
    private static readonly Vector3d Y = new(0, 1, 0);
    private static readonly Vector3d Z = new(0, 0, 1);
    private static readonly TorusSurface3d Ring = new(Frame3d.Identity, 5, 2);

    private readonly record struct RadialFixture(Frame3d Frame, double Radius, double Slope, Bounds2d Domain)
    {
        public RadialSurfaceIntersection Intersect(TorusFaceLabel torus, Bounds2d domain) => Slope == 0 ?
            SurfaceIntersections.IntersectTorusCylinder(torus, domain, new(Frame, Radius), Domain) :
            SurfaceIntersections.IntersectTorusCone(torus, domain, new(Frame, Radius, Math.Atan(Slope)), Domain);
    }

    /// <summary>Compares the bounded spatial curves and tangency classes with pinned SolidCore scenes.</summary>
    [Test]
    [Arguments("coaxial-cylinder", 2)]
    [Arguments("coaxial-tangent", 1)]
    [Arguments("coaxial-gap", 0)]
    [Arguments("coaxial-cone", 2)]
    [Arguments("parallel-offset-cylinder", 2)]
    [Arguments("parallel-trimmed-cylinder", 2)]
    [Arguments("skew-cylinder", 4)]
    [Arguments("skew-cone", 1)]
    [Arguments("spindle-coaxial-cylinder", 4)]
    public async Task Should_match_native_torus_and_radial_sections(string fixture, int components)
    {
        var (major, minor, origin, axis, radius, slope, clip) = fixture switch
        {
            "coaxial-tangent" => (5d, 2d, new Point3d(0, 0, -6), Z, 7d, 0d, false),
            "coaxial-gap" => (5d, 2d, new Point3d(0, 0, -6), Z, 8d, 0d, false),
            "coaxial-cone" => (5d, 2d, new Point3d(0, 0, -6), Z, 4d, 1d / 6, false),
            "parallel-offset-cylinder" => (5d, 2d, new Point3d(5, 0, -6), Z, 1.4, 0d, false),
            "parallel-trimmed-cylinder" => (5d, 2d, new Point3d(5, 0, -6), Z, 1.4, 0d, true),
            "skew-cylinder" => (5d, 2d, new Point3d(-6, 0, .4), X, 2.8, 0d, false),
            "skew-cone" => (5d, 2d, new Point3d(-4.8, 1, -3.6), new Vector3d(.8, 0, .6), 1.5, 1d / 6, false),
            "spindle-coaxial-cylinder" => (1d, 2d, new Point3d(0, 0, -6), Z, .5, 0d, false),
            _ => (5d, 2d, new Point3d(0, 0, -6), Z, 5d, 0d, false),
        };
        var torus = new TorusFaceLabel(Frame3d.Identity, major, minor, 0);
        var torusDomain = clip ? new Bounds2d(0, Degrees(20), Degrees(60), Degrees(260)) : FullTorus;
        var radialDomain = clip ? new Bounds2d(0, 3, Degrees(105), 10) : FullRadial;
        var radial = new RadialFixture(Frame(origin, axis, Y), radius, slope, radialDomain);
        var hit = radial.Intersect(torus, torusDomain);
        var curves = hit.Curves.ToArray();
        var points = hit.Points.ToArray();
        var native = await SolidCoreReference.ReadObservations("surface_sections", "TEDTOOLKIT_SURFACE_SECTIONS_SOLIDCORE_REFERENCE");
        var key = $"torus-radial-{fixture}";
        await Assert.That(points.Length).IsEqualTo((int)native[key][1]);
        await Assert.That(CountComponents(curves)).IsEqualTo(components);
        await Assert.That(curves.Any(arc => arc.IsTangent)).IsEqualTo(native[key][2] > 0);
        for (var i = 0; i < (int)(native[key][0] + native[key][1]); i++)
        {
            var row = native[$"{key}-{i}"];
            var tangent = row[0] == 1;
            var relevant = curves.Where(curve => curve.IsTangent == tangent).ToArray();
            for (var j = 1; j < row.Length; j += 3)
            {
                var point = new Point3d(row[j], row[j + 1], row[j + 2]);
                await Close(SpatialGap(relevant, torus, torusDomain, point, 4e-5), 0, 4e-5);
            }
        }
        if (fixture == "spindle-coaxial-cylinder")
        {
            // The pinned run observes the positive sheet. The negative
            // radius gives two additional latitudes at z = ±sqrt(7)/2.
            var height = Math.Sqrt(7) / 2;
            await Close(SpatialGap(curves, torus, torusDomain, new(-.5, 0, height), 1e-9), 0, 1e-9);
            await Close(SpatialGap(curves, torus, torusDomain, new(-.5, 0, -height), 1e-9), 0, 1e-9);
        }
        if (origin.X != 0 || origin.Y != 0)
            await CheckLatitudeIntersections(hit, torus, torusDomain, radial);
        await CheckLifts(hit);
    }

    /// <summary>Clips the common latitude to both charts when the radial axis points backwards.</summary>
    [Test]
    public async Task Should_clip_exact_latitudes_on_reversed_shifted_charts()
    {
        var cylinder = new CylinderSurface3d(Frame(new(0, 0, 4), Z.Scale(-1), Y), 5);
        var torus = new TorusSurface3d(Frame3d.Identity, 5, 2, .4);
        var hit = SurfaceIntersections.IntersectTorusCylinder(torus, new(.2, .1, 2.1, 4.9),
            cylinder, new(.1, 1, 1.1, 4));
        var arc = hit.Curves.ToArray().Single();
        var from = Math.PI / 2 - 1.1;
        var to = Math.PI / 2 - .1;
        await Assert.That(arc.Curve.Degree).IsEqualTo(2);
        await Close(arc.Curve.ControlPoints[0].OffsetFrom(Ring.Evaluate(from, Math.PI / 2)).Length, 0, 1e-9);
        await Close(arc.Curve.ControlPoints[^1].OffsetFrom(Ring.Evaluate(to, Math.PI / 2)).Length, 0, 1e-9);
        await Close(arc.Curve.GetArcLength(relativeTolerance: 1e-10), 5, 1e-9);
        await CheckLifts(hit);
    }

    /// <summary>Preserves both close crossing latitudes as the cylinder approaches a tangent radius.</summary>
    [Test]
    public async Task Should_keep_near_tangent_coaxial_latitudes_separate()
    {
        var radius = 7 - 1e-10;
        var cylinder = new CylinderSurface3d(Frame3d.Identity.Translate(new(0, 0, -6)), radius);
        var hit = SurfaceIntersections.IntersectTorusCylinder(Ring, FullTorus, cylinder, FullRadial);
        var curves = hit.Curves.ToArray().OrderBy(arc => arc.Curve.ControlPoints[0].Z).ToArray();
        var height = Math.Sqrt((7 - radius) * (radius - 3));
        await Assert.That(curves.Length).IsEqualTo(2);
        await Assert.That(curves.Any(arc => arc.IsTangent)).IsFalse();
        await Close(curves[0].Curve.ControlPoints[0].Z, -height, 1e-10);
        await Close(curves[1].Curve.ControlPoints[0].Z, height, 1e-10);
        await CheckLifts(hit);
    }

    /// <summary>Classifies the outside and hole contacts of a parallel offset cylinder as single points.</summary>
    [Test]
    [Arguments(8d, 1d, 7d)]
    [Arguments(1d, 2d, 3d)]
    public async Task Should_keep_one_contact_at_a_parallel_cylinder_tangency(double offset, double radius, double x)
    {
        var cylinder = new CylinderSurface3d(Frame3d.Identity.Translate(new(offset, 0, -6)), radius);
        var hit = SurfaceIntersections.IntersectTorusCylinder(Ring, FullTorus, cylinder, FullRadial);
        await Assert.That(hit.Curves.Length).IsEqualTo(0);
        await Close(hit.Points.ToArray().Single().Point.OffsetFrom(new(x, 0, 0)).Length, 0, 1e-10);
        await CheckLifts(hit);
    }

    /// <summary>Retains the loop that resolves a tangent latitude when the cylinder axis moves sideways.</summary>
    [Test]
    public async Task Should_keep_the_loop_created_by_a_small_offset_at_tangency()
    {
        const double offset = 1e-9;
        var cylinder = new CylinderSurface3d(Frame3d.Identity.Translate(new(offset, 0, -6)), 7);
        var hit = SurfaceIntersections.IntersectTorusCylinder(Ring, FullTorus, cylinder, FullRadial);
        var curves = hit.Curves.ToArray();
        await Assert.That(CountComponents(curves)).IsEqualTo(1);
        await Assert.That(hit.Points.Length).IsEqualTo(0);
        var torus = new TorusFaceLabel(Frame3d.Identity, 5, 2, 0);
        var height = Math.Sqrt(offset * (4 - offset));
        await Close(SpatialGap(curves, torus, FullTorus, new(offset - 7, 0, height), 1e-8), 0, 1e-8);
        await Close(SpatialGap(curves, torus, FullTorus, new(offset - 7, 0, -height), 1e-8), 0, 1e-8);
        await CheckLifts(hit);
    }

    /// <summary>Retains an isolated horn pole alongside a regular coaxial cone section.</summary>
    [Test]
    public async Task Should_return_a_collapsed_horn_section_once()
    {
        var torus = new TorusFaceLabel(Frame3d.Identity, 2, 2, 0);
        var cone = new ConeSurface3d(Frame3d.Identity, 0, Math.Atan(.5));
        var hit = SurfaceIntersections.IntersectTorusCone(torus, FullTorus, cone, new(0, 0, Math.Tau, 4));
        await Assert.That(CountComponents(hit.Curves.ToArray())).IsEqualTo(1);
        var point = hit.Points.ToArray().Single();
        await Close(point.Point.OffsetFrom(default).Length, 0, 1e-10);
        await Close(hit.Curves[0].Curve.ControlPoints[0].Z, 1.6, 1e-10);
        await CheckLifts(hit);
    }

    /// <summary>Preserves an exact common meridian and the other intersections of the same surfaces.</summary>
    [Test]
    [Arguments(0d)]
    [Arguments(.25)]
    public async Task Should_keep_a_shared_meridian_and_the_other_branches(double slope)
    {
        var torus = new TorusFaceLabel(Frame3d.Identity, 5, 2, 0);
        var radial = new RadialFixture(Frame(new(5, -6, 0), Y, X), 2 - 6 * slope, slope, FullRadial);
        var hit = radial.Intersect(torus, FullTorus);
        var curves = hit.Curves.ToArray();
        var circles = curves.Where(piece => piece.Curve.Degree == 2).ToArray();
        await Assert.That(hit.Points.Length).IsEqualTo(0);
        await Assert.That(curves.Any(piece => piece.Curve.Degree > 2)).IsTrue();
        await Assert.That(circles.All(arc => arc.IsTangent == (slope == 0))).IsTrue();
        await Close(circles.Sum(arc => arc.Curve.GetArcLength(relativeTolerance: 1e-10)), 2 * Math.Tau, 1e-8);
        foreach (var arc in circles)
        {
            await Close(arc.Curve.ControlPoints[0].Y, 0, 1e-10);
            await Close(arc.Curve.ControlPoints[^1].Y, 0, 1e-10);
        }
        if (slope == 0)
            await Assert.That(CountComponents(curves)).IsEqualTo(1);
        await CheckLatitudeIntersections(hit, torus, FullTorus, radial);
        await CheckLifts(hit);
    }

    private static async Task CheckLatitudeIntersections(RadialSurfaceIntersection hit, TorusFaceLabel torus,
        Bounds2d domain, RadialFixture radial)
    {
        var curves = hit.Curves.ToArray();
        for (var i = 0; i < 28; i++)
        {
            var v = domain.V.Evaluate((i + .39) / 28);
            var (s, c) = Math.SinCos(v + torus.TubeStartRadians);
            var radius = torus.MajorRadius + torus.MinorRadius * c;
            var height = torus.MinorRadius * s;
            var u = domain.U.Min;
            var before = Residual(u);
            for (var j = 1; j <= 64; j++)
            {
                var next = domain.U.Evaluate(j / 64d);
                var after = Residual(next);
                if (Math.Sign(before) != Math.Sign(after))
                {
                    var a = u;
                    var b = next;
                    for (var k = 0; k < 42; k++)
                    {
                        var center = a + (b - a) / 2;
                        if (Math.Sign(Residual(center)) == Math.Sign(before))
                            a = center;
                        else
                            b = center;
                    }
                    var point = Point(a + (b - a) / 2);
                    var local = radial.Frame.ToLocal(point);
                    if (radial.Domain.V.Contains(local.Z) && Turn(Math.Atan2(local.Y, local.X) - radial.Domain.Min.X) <= radial.Domain.Width)
                        await Close(SpatialGap(curves, torus, domain, point, Tolerance), 0, Tolerance);
                }
                (u, before) = (next, after);
            }

            Point3d Point(double angle) => torus.Frame.ToWorld(new Point3d(radius * Math.Cos(angle), radius * Math.Sin(angle), height));
            double Residual(double angle)
            {
                var p = radial.Frame.ToLocal(Point(angle));
                return double.Hypot(p.X, p.Y) - Math.Abs(radial.Radius + radial.Slope * p.Z);
            }
        }
    }

    private static double SpatialGap(RadialSurfaceIntersectionCurve[] curves, TorusFaceLabel torus,
        Bounds2d domain, Point3d point, double tolerance)
    {
        var local = torus.Frame.ToLocal(point);
        var angle = Math.Atan2(local.Y, local.X) - domain.Min.X;
        var first = ConicSplineForm.ParameterAtAngle(Turn(angle));
        var second = ConicSplineForm.ParameterAtAngle(Turn(angle + Math.PI));
        foreach (var piece in curves)
        {
            if (GapAtAngle(piece, first, point) <= tolerance ||
                torus.MinorRadius > torus.MajorRadius && GapAtAngle(piece, second, point) <= tolerance)
                return 0;
        }
        return curves.Select(piece => piece.Curve.SolvePoint(point, new(SingleResult: true)).Single().Distance)
            .DefaultIfEmpty(double.PositiveInfinity).Min();
    }

    private static double GapAtAngle(RadialSurfaceIntersectionCurve arc, double u, Point3d point)
    {
        var trim = arc.FirstParameters;
        var lo = trim.DomainStart;
        var hi = trim.DomainEnd;
        if (!new ParameterInterval(trim.Evaluate(lo).X, trim.Evaluate(hi).X).Contains(u, 1e-9))
            return double.PositiveInfinity;
        for (var j = 0; j < 39; j++)
        {
            var t = lo + (hi - lo) / 2;
            if (trim.Evaluate(t).X < u)
                lo = t;
            else
                hi = t;
        }
        return arc.Curve.Evaluate(lo + (hi - lo) / 2).OffsetFrom(point).Length;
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
                foreach (var piece in remaining.Where(piece => Touches(piece, first) || Touches(piece, last)).ToArray())
                {
                    remaining.Remove(piece);
                    queue.Enqueue(piece);
                }
            }
        }
        return count;

        static bool Touches(RadialSurfaceIntersectionCurve arc, Point3d point) =>
            arc.Curve.ControlPoints[0].OffsetFrom(point).Length <= 1e-7 ||
            arc.Curve.ControlPoints[^1].OffsetFrom(point).Length <= 1e-7;
    }

    private static async Task CheckLifts(RadialSurfaceIntersection hit)
    {
        foreach (var point in hit.Points.ToArray())
        {
            await Lift(hit.FirstSurface, point.FirstParameters, point.Point, Tolerance);
            await Lift(hit.SecondSurface, point.SecondParameters, point.Point, Tolerance);
        }
        foreach (var piece in hit.Curves.ToArray())
        {
            var range = new ParameterInterval(piece.Curve.DomainStart, piece.Curve.DomainEnd);
            await Assert.That(new ParameterInterval(piece.FirstParameters.DomainStart, piece.FirstParameters.DomainEnd)).IsEqualTo(range);
            await Assert.That(new ParameterInterval(piece.SecondParameters.DomainStart, piece.SecondParameters.DomainEnd)).IsEqualTo(range);
            await Assert.That(piece.LiftDeviationBound).IsLessThanOrEqualTo(Tolerance);
            for (var i = 0; i <= 80; i++)
            {
                var t = range.Evaluate(i / 80d);
                var point = piece.Curve.Evaluate(t);
                var a = piece.FirstParameters.Evaluate(t);
                var b = piece.SecondParameters.Evaluate(t);
                await Lift(hit.FirstSurface, new(a.X, a.Y), point, piece.LiftDeviationBound);
                await Lift(hit.SecondSurface, new(b.X, b.Y), point, piece.LiftDeviationBound);
            }
        }
    }

    private static async Task Lift(SurfaceSplineForm form, Point2d u, Point3d point, double bound)
    {
        var uv = form.ModeledDomain.Clamp(u);
        await Close(double.Hypot(u.X - uv.X, u.Y - uv.Y), 0, 1e-11);
        await Close(form.Spline.Evaluate(uv.X, uv.Y).OffsetFrom(point).Length, 0, bound + 1e-11);
    }

    private static Frame3d Frame(Point3d origin, Vector3d axis, Vector3d seam) =>
        Frame3d.TryCreateFromStep(origin, axis, seam, out var frame) ? frame : throw new InvalidOperationException("Invalid test frame.");

    private static async Task Close(double actual, double expected, double tolerance) =>
        await Assert.That(Math.Abs(actual - expected)).IsLessThanOrEqualTo(tolerance);

    private static double Degrees(double value) => value * (Math.PI / 180);
    private static double Turn(double angle) => (angle % Math.Tau + Math.Tau) % Math.Tau;
}
