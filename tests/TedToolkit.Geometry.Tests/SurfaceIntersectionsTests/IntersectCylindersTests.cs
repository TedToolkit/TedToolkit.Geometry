namespace TedToolkit.Geometry.Tests.SurfaceIntersectionsTests;

internal sealed class IntersectCylindersTests
{
    private const double Tolerance = 1e-6;
    private static readonly Bounds2d Whole = new(0, 0, Math.Tau, 12);
    private static readonly Vector3d Orthogonal = new(1, 0, 0);
    private static readonly Vector3d Oblique = new(.8, 0, .6);
    private static readonly CylinderSurface3d First = new(Frame3d.Identity.Translate(new(0, 0, -6)), 2);

    /// <summary>Compares bounded sections against pinned Rust samples and independent generator roots.</summary>
    [Test]
    [Arguments("unequal-orthogonal", 2)]
    [Arguments("unequal-oblique", 2)]
    [Arguments("skew-equal", 1)]
    [Arguments("skew-unequal", 1)]
    [Arguments("skew-separate", 0)]
    [Arguments("skew-contact", 0)]
    [Arguments("unequal-window", 1)]
    public async Task Should_match_native_general_cylinder_sections(string fixture, int components)
    {
        var (axis, distance, radius, da, db) = fixture switch
        {
            "unequal-oblique" => (Oblique, 0d, 1.5, Whole, Whole),
            "skew-equal" => (Orthogonal, .7, 2d, Whole, Whole),
            "skew-unequal" => (Oblique, 2.5, 1.5, Whole, Whole),
            "skew-separate" => (Orthogonal, 4.5, 2d, Whole, Whole),
            "skew-contact" => (Orthogonal, 4d, 2d, Whole, Whole),
            "unequal-window" => (Orthogonal, 0d, 3d, new Bounds2d(Degrees(28), 6, Degrees(230), 10),
                new Bounds2d(0, 5, Degrees(270), 7)),
            _ => (Orthogonal, 0d, 3d, Whole, Whole),
        };
        var second = Cylinder(axis, distance, radius);
        var hit = SurfaceIntersections.IntersectCylinders(First, da, second, db);
        var curves = hit.Curves.ToArray();
        var points = hit.Points.ToArray();
        var native = await SolidCoreReference.ReadObservations("surface_sections", "TEDTOOLKIT_SURFACE_SECTIONS_SOLIDCORE_REFERENCE");
        var key = $"general-cylinders-{fixture}";
        await Assert.That(hit.SupportingSurfacesCoincident).IsFalse();
        await Assert.That(hit.Overlaps.Length).IsEqualTo(0);
        await Assert.That(points.Length).IsEqualTo((int)native[key][1]);
        await Assert.That(CountComponents(curves)).IsEqualTo(components);
        for (var i = 0; i < (int)(native[key][0] + native[key][1]); i++)
        {
            var row = native[$"{key}-{i}"];
            for (var j = 1; j < row.Length; j += 3)
            {
                var point = new Point3d(row[j], row[j + 1], row[j + 2]);
                if (row[0] == 2)
                    await Close(points.Single().Point.OffsetFrom(point).Length, 0, 1e-6);
                else
                    await Close(ClosestGap(curves, point), 0, 3e-5);
            }
        }
        foreach (var point in points)
        {
            await CheckLift(hit.FirstSurface, point.FirstParameters, point.Point, Tolerance);
            await CheckLift(hit.SecondSurface, point.SecondParameters, point.Point, Tolerance);
        }
        await CheckCurves(hit);
        foreach (var sample in ExpectedInteriorPoints(First, da, second, db))
            await CheckCoverage(curves, First, da, sample, Tolerance);
    }

    /// <summary>Verifies that a small skew loop remains a loop as the cylinders approach external contact.</summary>
    [Test]
    [Arguments(1e-5, 1e-6)]
    [Arguments(1e-11, 1e-8)]
    public async Task Should_keep_small_loop_near_skew_tangency(double gap, double tolerance)
    {
        var second = Cylinder(Orthogonal, 4 - gap, 2);
        var result = SurfaceIntersections.IntersectCylinders(First, Whole, second, Whole, tolerance);
        var curves = result.Curves.ToArray();
        await Assert.That(result.Points.Length).IsEqualTo(0);
        await Assert.That(curves.Length).IsEqualTo(2);
        await Assert.That(CountComponents(curves)).IsEqualTo(1);
        var radiusAtTurn = Math.Sqrt(gap * (4 - gap));
        await Close(SpatialGap(curves, First, Whole, new(0, 2, radiusAtTurn)), 0, 1e-8);
        await Close(SpatialGap(curves, First, Whole, new(0, 2, -radiusAtTurn)), 0, 1e-8);
        await CheckCurves(result, tolerance);
    }

    /// <summary>Verifies that only the two height extrema survive a tangent closed axial clip.</summary>
    [Test]
    public async Task Should_keep_isolated_contacts_at_a_height_extremum()
    {
        var second = Cylinder(Orthogonal, 0, 3);
        var clipped = new Bounds2d(0, 9, Math.Tau, 11);
        var hit = SurfaceIntersections.IntersectCylinders(First, clipped, second, Whole);
        var swapped = SurfaceIntersections.IntersectCylinders(second, Whole, First, clipped);
        foreach (var result in new[] { hit, swapped })
        {
            await Assert.That(result.Curves.Length).IsEqualTo(0);
            var points = result.Points.ToArray().OrderBy(sample => sample.Point.X).ToArray();
            await Assert.That(points.Length).IsEqualTo(2);
            await Close(points[0].Point.OffsetFrom(new(-2, 0, 3)).Length, 0, 1e-8);
            await Close(points[1].Point.OffsetFrom(new(2, 0, 3)).Length, 0, 1e-8);
            foreach (var point in points)
            {
                await CheckLift(result.FirstSurface, point.FirstParameters, point.Point, Tolerance);
                await CheckLift(result.SecondSurface, point.SecondParameters, point.Point, Tolerance);
            }
        }
    }

    /// <summary>Checks the same spatial trace with exchanged supports and rotated, partial angular windows.</summary>
    [Test]
    public async Task Should_preserve_clipped_skew_locus_when_swapped()
    {
        var da = new Bounds2d(-.4, 4, 3.2, 9);
        var db = new Bounds2d(.4, 3, 4.1, 8);
        var second = Cylinder(Oblique, 1.3, 1.5);
        var hit = SurfaceIntersections.IntersectCylinders(First, da, second, db);
        var swapped = SurfaceIntersections.IntersectCylinders(second, db, First, da);
        var curves = hit.Curves.ToArray();
        var reverse = swapped.Curves.ToArray();
        await Assert.That(curves.Length).IsGreaterThan(0);
        await Assert.That(CountComponents(curves)).IsEqualTo(CountComponents(reverse));
        await CheckCurves(hit);
        await CheckCurves(swapped);
        foreach (var curve in curves)
        {
            var range = new ParameterInterval(curve.Curve.DomainStart, curve.Curve.DomainEnd);
            for (var i = 0; i <= 12; i++)
            {
                var t = range.Evaluate(i / 12d);
                await CheckCoverage(reverse, second, db, curve.Curve.Evaluate(t), 3 * Tolerance);
            }
        }
    }

    /// <summary>Checks that the general entry point preserves exact line and paired ellipse results.</summary>
    [Test]
    public async Task Should_reuse_exact_parallel_and_crossing_sections()
    {
        var parallel = new CylinderSurface3d(First.Frame.Translate(new(2, 0, 0)), 2);
        var lines = SurfaceIntersections.IntersectCylinders(First, Whole, parallel, Whole);
        await Assert.That(lines.Curves.Length).IsEqualTo(2);
        foreach (var piece in lines.Curves.ToArray())
            await Assert.That(piece.Curve.Degree).IsEqualTo(1);

        var crossed = SurfaceIntersections.IntersectCylinders(First, Whole, Cylinder(Orthogonal, 0, 2), Whole);
        await Assert.That(crossed.Curves.Length).IsEqualTo(4);
        foreach (var piece in crossed.Curves.ToArray())
            await Assert.That(piece.Curve.Degree).IsEqualTo(2);
    }

    /// <summary>Checks the nonzero tangent of a fillet rib at a common tangent plane.</summary>
    [Test]
    [Arguments(0d, false)]
    [Arguments(.47, false)]
    [Arguments(.47, true)]
    public async Task Should_keep_tangent_end_rib_regular_across_a_cylindrical_seam(double chartLead, bool swapped)
    {
        var down = new Vector3d(0, -1, 0);
        if (!Frame3d.TryCreate(new(40, 2, 8), down, new(0, 0, 1), out var roundFrame) ||
            !Frame3d.TryCreate(new(40, 8, 10), down, new(-1, 0, 0), out var capFrame))
            throw new InvalidOperationException("The tangent rib supports have no frames.");
        var round = new CylinderSurface3d(roundFrame, 2);
        var cap = new CylinderSurface3d(capFrame, 8);
        var quarter = Math.PI / 2;
        var roundDomain = new Bounds2d(-chartLead, 0, quarter, 40);
        var capDomain = new Bounds2d(-chartLead, 0, quarter, 2);
        var hit = swapped ? SurfaceIntersections.IntersectCylinders(cap, capDomain, round, roundDomain, 1e-7) :
            SurfaceIntersections.IntersectCylinders(round, roundDomain, cap, capDomain, 1e-7);
        await Assert.That(hit.Points.Length).IsEqualTo(0);
        await Assert.That(hit.Curves.Length).IsEqualTo(1);
        var rib = hit.Curves[0].Curve;
        var (start, tangent) = rib.EvaluateWithDerivative(rib.DomainStart);
        await Close(start.OffsetFrom(new(40, 0, 8)).Length, 0, 1e-9);
        await Close(rib.Evaluate(rib.DomainEnd).OffsetFrom(new(40 - Math.Sqrt(28), 2, 10)).Length, 0, 1e-9);
        await Assert.That(tangent.Length).IsGreaterThan(1);
        await Close(tangent.X / tangent.Z, -2, 2e-3);
        await CheckCurves(hit, 1e-7);

        var native = await SolidCoreReference.ReadObservations("tangent_end_round", "TEDTOOLKIT_TANGENT_END_ROUND_SOLIDCORE_REFERENCE");
        var points = native["front-rib"];
        var pieces = hit.Curves.ToArray();
        await Assert.That(points.Length).IsEqualTo(51);
        for (var i = 0; i < points.Length; i += 3)
            await Close(ClosestGap(pieces, new(points[i], points[i + 1], points[i + 2])), 0, 2e-7);
    }

    private static CylinderSurface3d Cylinder(Vector3d axis, double distance, double radius)
    {
        if (!Frame3d.TryCreateFromStep(new(-6 * axis.X, distance, -6 * axis.Z), axis, new(0, 1, 0), out var frame))
            throw new InvalidOperationException("The fixture cylinder has no frame.");
        return new(frame, radius);
    }

    private static IEnumerable<Point3d> ExpectedInteriorPoints(CylinderSurface3d first, Bounds2d da,
        CylinderSurface3d second, Bounds2d db)
    {
        const int divisions = 240;
        var anchor = da.V.Midpoint;
        var direction = first.Frame.ZAxis.Cross(second.Frame.ZAxis);
        var quadratic = direction.LengthSquared;
        for (var i = 0; i < divisions; i++)
        {
            var angle = da.U.Evaluate((i + .37) / divisions);
            var vertex = first.Evaluate(angle, anchor);
            var toAxis = vertex.OffsetFrom(second.Frame.Origin).Cross(second.Frame.ZAxis);
            var linear = direction.Dot(toAxis);
            var constant = toAxis.LengthSquared - second.Radius * second.Radius;
            var discriminant = Math.FusedMultiplyAdd(linear, linear, -quadratic * constant);
            if (discriminant < 0)
                continue;
            var root = Math.Sqrt(discriminant);
            foreach (var delta in new[] { (-linear - root) / quadratic, (-linear + root) / quadratic })
            {
                if (!da.V.Contains(anchor + delta))
                    continue;
                var point = vertex.Along(first.Frame.ZAxis, delta);
                var q = second.Frame.ToLocal(point);
                if (db.V.Contains(q.Z) && Turn(Math.Atan2(q.Y, q.X) - db.U.Min) <= db.Width)
                    yield return point;
            }
        }
    }

    private static double SpatialGap(RadialSurfaceIntersectionCurve[] curves,
        CylinderSurface3d first, Bounds2d domain, Point3d point)
    {
        var local = first.Frame.ToLocal(point);
        var angle = Turn(Math.Atan2(local.Y, local.X) - domain.U.Min);
        var best = double.PositiveInfinity;
        foreach (var arc in curves)
        {
            best = Math.Min(best, GapAt(arc, angle));
            if (angle <= 1e-7 || angle >= Math.Tau - 1e-7)
                best = Math.Min(best, GapAt(arc, angle <= 1e-7 ? Math.Tau : 0));
        }
        return best;

        double GapAt(RadialSurfaceIntersectionCurve arc, double a)
        {
            var u = ConicSplineForm.ParameterAtAngle(a);
            var curve = arc.Curve;
            var trim = arc.FirstParameters;
            var lo = curve.DomainStart;
            var hi = curve.DomainEnd;
            var u0 = trim.Evaluate(lo).X;
            var u1 = trim.Evaluate(hi).X;
            if (u < u0 - 1e-4 || u > u1 + 1e-4)
                return double.PositiveInfinity;
            for (var i = 0; i < 44; i++)
            {
                var mid = lo + (hi - lo) / 2;
                if (trim.Evaluate(mid).X < u)
                    lo = mid;
                else
                    hi = mid;
            }
            return curve.Evaluate(lo + (hi - lo) / 2).OffsetFrom(point).Length;
        }
    }

    private static async Task CheckCoverage(RadialSurfaceIntersectionCurve[] curves, CylinderSurface3d first,
        Bounds2d domain, Point3d sample, double tolerance)
    {
        var gap = SpatialGap(curves, first, domain, sample);
        if (gap > tolerance)
            gap = ClosestGap(curves, sample);
        await Close(gap, 0, tolerance);
    }

    private static double ClosestGap(RadialSurfaceIntersectionCurve[] curves, Point3d point) =>
        curves.Select(piece => piece.Curve.SolvePoint(point, new(SingleResult: true)).Single().Distance)
            .DefaultIfEmpty(double.PositiveInfinity).Min();

    private static int CountComponents(RadialSurfaceIntersectionCurve[] pieces)
    {
        var remaining = pieces.ToList();
        var count = 0;
        while (remaining.Count > 0)
        {
            var queue = new Queue<RadialSurfaceIntersectionCurve>();
            queue.Enqueue(remaining[^1]);
            remaining.RemoveAt(remaining.Count - 1);
            count++;
            while (queue.TryDequeue(out var current))
            {
                var first = current.Curve.ControlPoints[0];
                var last = current.Curve.ControlPoints[^1];
                foreach (var piece in remaining.Where(piece =>
                    IsEndpoint(piece, first) || IsEndpoint(piece, last)).ToArray())
                {
                    remaining.Remove(piece);
                    queue.Enqueue(piece);
                }
            }
        }
        return count;

        static bool IsEndpoint(RadialSurfaceIntersectionCurve piece, Point3d point) =>
            piece.Curve.ControlPoints[0].OffsetFrom(point).Length <= 1e-7 ||
            piece.Curve.ControlPoints[^1].OffsetFrom(point).Length <= 1e-7;
    }

    private static async Task CheckCurves(RadialSurfaceIntersection hit, double tolerance = Tolerance)
    {
        foreach (var arc in hit.Curves.ToArray())
        {
            var range = new ParameterInterval(arc.Curve.DomainStart, arc.Curve.DomainEnd);
            await Assert.That(arc.IsTangent).IsFalse();
            await Assert.That(new ParameterInterval(arc.FirstParameters.DomainStart, arc.FirstParameters.DomainEnd)).IsEqualTo(range);
            await Assert.That(new ParameterInterval(arc.SecondParameters.DomainStart, arc.SecondParameters.DomainEnd)).IsEqualTo(range);
            await Assert.That(arc.LiftDeviationBound).IsLessThanOrEqualTo(tolerance);
            for (var i = 0; i <= 140; i++)
            {
                var t = range.Evaluate(i / 140d);
                var point = arc.Curve.Evaluate(t);
                var a = arc.FirstParameters.Evaluate(t);
                var b = arc.SecondParameters.Evaluate(t);
                await CheckLift(hit.FirstSurface, new(a.X, a.Y), point, arc.LiftDeviationBound);
                await CheckLift(hit.SecondSurface, new(b.X, b.Y), point, arc.LiftDeviationBound);
            }
        }
    }

    private static async Task CheckLift(SurfaceSplineForm form, Point2d uv, Point3d point, double bound)
    {
        var inside = form.ModeledDomain.Clamp(uv);
        await Close(double.Hypot(inside.X - uv.X, inside.Y - uv.Y), 0, 1e-11);
        await Close(form.Spline.Evaluate(inside.X, inside.Y).OffsetFrom(point).Length, 0, bound + 1e-11);
    }

    private static async Task Close(double actual, double expected, double tolerance) =>
        await Assert.That(Math.Abs(actual - expected)).IsLessThanOrEqualTo(tolerance);

    private static double Degrees(double degrees) => degrees * (Math.PI / 180);
    private static double Turn(double radians) => (radians % Math.Tau + Math.Tau) % Math.Tau;
}
