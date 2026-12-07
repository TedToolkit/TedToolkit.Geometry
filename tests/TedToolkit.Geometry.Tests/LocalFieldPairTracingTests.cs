namespace TedToolkit.Geometry.Tests;

internal sealed class LocalFieldPairTracingTests
{
    private const double Tolerance = 1e-6;

    [Test]
    [Arguments("local-pair-touch", .42, .57, 0d, false)]
    [Arguments("local-pair-touch-swapped", .42, .57, 0d, true)]
    [Arguments("local-pair-touch-centered", .5, .5, 0d, false)]
    [Arguments("local-pair-separated", .42, .57, .00004, false)]
    [Arguments("local-pair-small-loop", .42, .57, -.00088, false)]
    public async Task Should_match_the_pinned_free_form_contacts_and_nearby_transverse_loop(
        string name, double u, double v, double offset, bool swap)
    {
        var expected = (await SplineImplicitFieldTests.ReadObservations())[name];
        var a = Surface(u, v, .55, offset);
        var b = Surface(0, 0, 0, 0);
        var first = SurfaceIntersections.PrepareSplineIntersectionPatch(swap ? b : a);
        var second = SurfaceIntersections.PrepareSplineIntersectionPatch(swap ? a : b);
        await Assert.That(SurfaceIntersections.TryIntersectSplineTraces(first, second, Tolerance, out var result)).IsTrue();
        var point = expected.Length > 1 && expected[1] == 1;
        await Assert.That(result!.Points.Length).IsEqualTo(point ? 1 : 0);
        await Assert.That(result.Curves.Length).IsEqualTo(point ? 0 : (int)expected[0]);
        await Assert.That(result.Junctions.Length).IsEqualTo(0);
        if (point)
        {
            var hit = result.Points.Span[0];
            await CheckWitness(first.Surface, second.Surface, hit, expected, 2);
            await Assert.That(hit.FirstParameters.OffsetFrom(new(u, v)).Length).IsLessThanOrEqualTo(Tolerance);
            return;
        }
        if (result.Curves.IsEmpty)
            return;

        var loop = result.Curves.Span[0];
        var range = new ParameterInterval(loop.Curve.DomainStart, loop.Curve.DomainEnd);
        await Assert.That(loop.IsTangent).IsFalse();
        await Assert.That(loop.Curve.Evaluate(range.Min).OffsetFrom(loop.Curve.Evaluate(range.Max)).Length)
            .IsLessThanOrEqualTo(Tolerance);
        for (var at = 2; at < expected.Length; at += 7)
        {
            var reference = new Point3d(expected[at], expected[at + 1], expected[at + 2]);
            var closest = loop.Curve.DropPoint(reference, new(), range).Solution;
            await Assert.That(closest.HasValue).IsTrue();
            var t = closest!.Value.Parameters.Min;
            var s = loop.FirstParameters.Evaluate(t);
            var r = loop.SecondParameters.Evaluate(t);
            await CheckWitness(first.Surface, second.Surface, new(loop.Curve.Evaluate(t), new(s.X, s.Y), new(r.X, r.Y)),
                expected, at);
        }
    }

    [Test]
    [Arguments("local-pair-valley-meeting", .57, false)]
    [Arguments("local-pair-valley-meeting-centered", .5, false)]
    [Arguments("local-pair-valley-meeting-clip", .57, true)]
    public async Task Should_match_pinned_valley_branches_that_meet_at_a_degenerate_contact(string name, double station, bool clipped)
    {
        const double across = .42;
        var expected = (await SplineImplicitFieldTests.ReadObservations())[name];
        var a = SurfaceIntersections.PrepareSplineIntersectionPatch(MeetingSurface(across, station));
        var b = SurfaceIntersections.PrepareSplineIntersectionPatch(Surface(0, 0, 0, 0),
            clipped ? new Bounds2d(.3, .24, .6, .85) : null);
        await Assert.That(SurfaceIntersections.TryIntersectSplineTraces(a, b, Tolerance, out var result)).IsTrue();
        await Assert.That(result!.Curves.Length).IsEqualTo((int)expected[0]);
        await Assert.That(result.Points.Length).IsEqualTo(0);
        await Assert.That(result.Junctions.Length).IsEqualTo(1);
        var junction = result.Junctions.Span[0];
        var exact = new Point3d(across, station, .15 * across * station);
        await Assert.That(junction.Point.OffsetFrom(exact).Length).IsLessThanOrEqualTo(2e-5);
        await Assert.That(junction.FirstParameters.OffsetFrom(new(across, station)).Length).IsLessThanOrEqualTo(2e-5);
        await Assert.That(junction.SecondParameters.OffsetFrom(new(across, station)).Length).IsLessThanOrEqualTo(2e-5);
        var pieces = result.Curves.ToArray();
        for (var at = 1; at < expected.Length;)
        {
            await Assert.That(expected[at++]).IsEqualTo(2);
            var reference = new Point3d(expected[at], expected[at + 1], expected[at + 2]);
            var branch = pieces.MinBy(c => Math.Min(c.Curve.Evaluate(c.Curve.DomainStart).OffsetFrom(reference).Length,
                c.Curve.Evaluate(c.Curve.DomainEnd).OffsetFrom(reference).Length))!;
            await Assert.That(branch.IsTangent).IsFalse();
            var interval = new ParameterInterval(branch.Curve.DomainStart, branch.Curve.DomainEnd);
            var near = branch.Curve.DropPoint(junction.Point, new(), interval).Solution;
            await Assert.That(near.HasValue).IsTrue();
            await Assert.That(near!.Value.Distance).IsLessThanOrEqualTo(Tolerance);
            for (var i = 0; i < 5; i++, at += 7)
            {
                var y = expected[at + 1];
                var depth = y - station;
                var x = across + Math.CopySign(Math.Sqrt(.16 / .55) * depth * depth, expected[at] - across);
                var nativeError = Math.Abs(x - expected[at]);
                // The native fitted curve drifts slightly across the very shallow separation near the meeting.
                // The exact profile resolves those stations while the original endpoints still determine the pairing.
                await Assert.That(nativeError).IsLessThanOrEqualTo(4e-5);
                double[] witness = [x, y, .15 * x * y, x, y, x, y];
                var point = new Point3d(witness[0], witness[1], witness[2]);
                var hit = branch.Curve.DropPoint(point, new(), interval).Solution;
                await Assert.That(hit.HasValue).IsTrue();
                var t = hit!.Value.Parameters.Min;
                var s = branch.FirstParameters.Evaluate(t);
                var r = branch.SecondParameters.Evaluate(t);
                var q = a.Surface.ActiveSurfaceBounds.Clamp(new(s.X, s.Y));
                var p = b.Surface.ActiveSurfaceBounds.Clamp(new(r.X, r.Y));
                await CheckWitness(a.Surface, b.Surface, new(branch.Curve.Evaluate(t), q, p), witness, 0);
            }
        }
    }

    [Test]
    [Arguments("local-pair-valley-ruling", .42, 0d, 0d, false)]
    [Arguments("local-pair-valley-centered", .5, 0d, 0d, false)]
    [Arguments("local-pair-valley-curved", .33, .21, 0d, true)]
    [Arguments("local-pair-valley-apart", .42, 0d, .00003, false)]
    [Arguments("local-pair-valley-split", .42, 0d, -.00022, false)]
    public async Task Should_match_pinned_tangent_valleys_and_distinguish_two_branches_from_separation(
        string name, double center, double bend, double offset, bool clipped)
    {
        var expected = (await SplineImplicitFieldTests.ReadObservations())[name];
        var a = SurfaceIntersections.PrepareSplineIntersectionPatch(ValleySurface(center, bend, offset),
            clipped ? new Bounds2d(.12, .18, .9, .87) : null);
        var b = SurfaceIntersections.PrepareSplineIntersectionPatch(Surface(0, 0, 0, 0),
            clipped ? new Bounds2d(.2, .23, .46, .82) : null);
        await Assert.That(SurfaceIntersections.TryIntersectSplineTraces(a, b, Tolerance, out var result)).IsTrue();
        await Assert.That(result!.Curves.Length).IsEqualTo((int)expected[0]);
        await Assert.That(result.Points.Length).IsEqualTo(0);
        await Assert.That(result.Junctions.Length).IsEqualTo(0);
        var pieces = result.Curves.ToArray();
        for (var at = 1; at < expected.Length;)
        {
            var tangent = expected[at++] == 3;
            var start = new Point3d(expected[at], expected[at + 1], expected[at + 2]);
            var branch = pieces.MinBy(c => Math.Min(c.Curve.Evaluate(c.Curve.DomainStart).OffsetFrom(start).Length,
                c.Curve.Evaluate(c.Curve.DomainEnd).OffsetFrom(start).Length))!;
            await Assert.That(branch.IsTangent).IsEqualTo(tangent);
            await Assert.That(branch.MaximumSampledDeviation).IsLessThanOrEqualTo(Tolerance);
            var interval = new ParameterInterval(branch.Curve.DomainStart, branch.Curve.DomainEnd);
            for (var i = 0; i < 5; i++, at += 7)
            {
                var point = new Point3d(expected[at], expected[at + 1], expected[at + 2]);
                var nearest = branch.Curve.DropPoint(point, new(), interval).Solution;
                await Assert.That(nearest.HasValue).IsTrue();
                var t = nearest!.Value.Parameters.Min;
                var spatial = branch.Curve.Evaluate(t);
                var s = branch.FirstParameters.Evaluate(t);
                var r = branch.SecondParameters.Evaluate(t);
                var q = a.Surface.ActiveSurfaceBounds.Clamp(new(s.X, s.Y));
                var p = b.Surface.ActiveSurfaceBounds.Clamp(new(r.X, r.Y));
                await CheckWitness(a.Surface, b.Surface, new(spatial, q, p), expected, at);
                if (tangent)
                    await Assert.That(spatial.X).IsEqualTo(center + bend * spatial.Y * spatial.Y).Within(2 * Tolerance);
            }
        }
    }

    [Test]
    [Arguments("local-pair-saddle", .42, .57, 0d, 0d, false)]
    [Arguments("local-pair-saddle-centered", .5, .5, 0d, 0d, false)]
    [Arguments("local-pair-saddle-clipped", .42, .57, .2, 0d, true)]
    [Arguments("local-pair-saddle-open", .42, .57, .2, .00015, false)]
    public async Task Should_match_pinned_crossings_and_keep_the_nonzero_saddle_open(
        string name, double u, double v, double rotation, double offset, bool clipped)
    {
        var expected = (await SplineImplicitFieldTests.ReadObservations())[name];
        var a = SurfaceIntersections.PrepareSplineIntersectionPatch(SaddleSurface(u, v, rotation, offset));
        var b = SurfaceIntersections.PrepareSplineIntersectionPatch(Surface(0, 0, 0, 0),
            clipped ? new Bounds2d(.32, .2, .7, .77) : null);
        await Assert.That(SurfaceIntersections.TryIntersectSplineTraces(a, b, Tolerance, out var result)).IsTrue();
        await Assert.That(result!.Curves.Length).IsEqualTo((int)expected[0]);
        await Assert.That(result.Points.Length).IsEqualTo(0);
        await Assert.That(result.Junctions.Length).IsEqualTo(offset == 0 ? 1 : 0);
        var pieces = result.Curves.ToArray();
        if (offset == 0)
        {
            var joint = result.Junctions.Span[0];
            var point = new Point3d(u, v, .15 * u * v);
            await Assert.That(joint.Point.OffsetFrom(point).Length).IsLessThanOrEqualTo(Tolerance);
            await Assert.That(joint.FirstParameters.OffsetFrom(new(u, v)).Length).IsLessThanOrEqualTo(Tolerance);
            await Assert.That(joint.SecondParameters.OffsetFrom(new(u, v)).Length).IsLessThanOrEqualTo(Tolerance);
            foreach (var piece in pieces)
            {
                var range = new ParameterInterval(piece.Curve.DomainStart, piece.Curve.DomainEnd);
                var start = piece.Curve.Evaluate(range.Min).OffsetFrom(joint.Point);
                var end = piece.Curve.Evaluate(range.Max).OffsetFrom(joint.Point);
                await Assert.That(start.Dot(end)).IsLessThan(0);
                var witness = piece.Curve.DropPoint(joint.Point, new(), range).Solution;
                await Assert.That(witness.HasValue).IsTrue();
                await Assert.That(witness!.Value.Distance).IsLessThanOrEqualTo(Tolerance);
            }
        }

        for (var at = 1; at < expected.Length;)
        {
            await Assert.That(expected[at++]).IsEqualTo(2);
            var start = new Point3d(expected[at], expected[at + 1], expected[at + 2]);
            var branch = pieces.MinBy(c => Math.Min(c.Curve.Evaluate(c.Curve.DomainStart).OffsetFrom(start).Length,
                c.Curve.Evaluate(c.Curve.DomainEnd).OffsetFrom(start).Length))!;
            var interval = new ParameterInterval(branch.Curve.DomainStart, branch.Curve.DomainEnd);
            for (var i = 0; i < 5; i++, at += 7)
            {
                var point = new Point3d(expected[at], expected[at + 1], expected[at + 2]);
                var nearest = branch.Curve.DropPoint(point, new(), interval).Solution;
                await Assert.That(nearest.HasValue).IsTrue();
                var t = nearest!.Value.Parameters.Min;
                var s = branch.FirstParameters.Evaluate(t);
                var r = branch.SecondParameters.Evaluate(t);
                var q = a.Surface.ActiveSurfaceBounds.Clamp(new(s.X, s.Y));
                var p = b.Surface.ActiveSurfaceBounds.Clamp(new(r.X, r.Y));
                await CheckWitness(a.Surface, b.Surface, new(branch.Curve.Evaluate(t), q, p), expected, at);
            }
        }
    }

    [Test]
    [Arguments("local-pair-shallow", 0d)]
    [Arguments("local-pair-curved-clip", .23)]
    public async Task Should_match_pinned_shallow_branches_clipped_by_both_working_rectangles(string name, double bend)
    {
        var expected = (await SplineImplicitFieldTests.ReadObservations())[name];
        var shallow = bend == 0;
        var aDomain = shallow ? new Bounds2d(.1, .29, .95, .92) : new(.12, .14, .9, .91);
        var bDomain = shallow ? new Bounds2d(.2, .23, .85, .81) : new(.2, .2, .5, .87);
        var a = SurfaceIntersections.PrepareSplineIntersectionPatch(ShallowSurface(bend), aDomain);
        var b = SurfaceIntersections.PrepareSplineIntersectionPatch(Surface(0, 0, 0, 0), bDomain);
        await Assert.That(SurfaceIntersections.TryIntersectSplineTraces(a, b, Tolerance, out var result)).IsTrue();
        await Assert.That(result!.Points.Length).IsEqualTo(0);
        await Assert.That(result.Curves.Length).IsEqualTo((int)expected[0]);
        var branch = result.Curves.Span[0];
        await Assert.That(branch.IsTangent).IsFalse();
        var interval = new ParameterInterval(branch.Curve.DomainStart, branch.Curve.DomainEnd);
        for (var at = 2; at < expected.Length; at += 7)
        {
            var reference = new Point3d(expected[at], expected[at + 1], expected[at + 2]);
            var closest = branch.Curve.DropPoint(reference, new(), interval).Solution;
            await Assert.That(closest.HasValue).IsTrue();
            var t = closest!.Value.Parameters.Min;
            var (point, tangent) = branch.Curve.EvaluateWithDerivative(t);
            var s = branch.FirstParameters.Evaluate(t);
            var r = branch.SecondParameters.Evaluate(t);
            var q = aDomain.Clamp(new(s.X, s.Y));
            var p = bDomain.Clamp(new(r.X, r.Y));
            await CheckWitness(a.Surface, b.Surface, new(point, q, p), expected, at);
            var ja = a.Surface.EvaluateWithDerivatives(q.X, q.Y);
            var jb = b.Surface.EvaluateWithDerivatives(p.X, p.Y);
            await Assert.That(tangent.Dot(ja.DerivativeU.Cross(ja.DerivativeV).Cross(jb.DerivativeU.Cross(jb.DerivativeV))))
                .IsGreaterThan(0);
        }
        await Assert.That(branch.Curve.Evaluate(interval.Min).Y).IsEqualTo(shallow ? .29 : .2).Within(Tolerance);
        if (shallow)
            await Assert.That(branch.Curve.Evaluate(interval.Max).Y).IsEqualTo(.81).Within(Tolerance);
        else
            await Assert.That(branch.Curve.Evaluate(interval.Max).X).IsEqualTo(.5).Within(Tolerance);
    }

    private static async Task CheckWitness(BSplineSurface a, BSplineSurface b, SurfaceIntersectionSample hit, double[] expected, int at)
    {
        await Assert.That(hit.Point.OffsetFrom(new(expected[at], expected[at + 1], expected[at + 2])).Length)
            .IsLessThanOrEqualTo(3 * Tolerance);
        await Assert.That(hit.FirstParameters.OffsetFrom(new(expected[at + 3], expected[at + 4])).Length)
            .IsLessThanOrEqualTo(3 * Tolerance);
        await Assert.That(hit.SecondParameters.OffsetFrom(new(expected[at + 5], expected[at + 6])).Length)
            .IsLessThanOrEqualTo(3 * Tolerance);
        var ua = hit.FirstParameters;
        var ub = hit.SecondParameters;
        await Assert.That(a.Evaluate(ua.X, ua.Y).OffsetFrom(hit.Point).Length).IsLessThanOrEqualTo(Tolerance);
        await Assert.That(b.Evaluate(ub.X, ub.Y).OffsetFrom(hit.Point).Length).IsLessThanOrEqualTo(Tolerance);
    }

    private static BSplineSurface Surface(double u, double v, double scale, double offset)
    {
        var su = Square(u);
        var sv = Square(v);
        var points = new Point3d[9];
        for (var i = 0; i < 3; i++)
        for (var j = 0; j < 3; j++)
        {
            var x = i / 2d;
            var y = j / 2d;
            points[i * 3 + j] = new(x, y, .15 * x * y + scale * (su[i] + sv[j]) + offset);
        }
        double[] knots = [0, 0, 0, 1, 1, 1];
        return new(2, 2, points, knots, knots);

        static double[] Square(double center) => [center * center, center * (center - 1), (1 - center) * (1 - center)];
    }

    private static BSplineSurface ShallowSurface(double bend)
    {
        var points = new Point3d[9];
        for (var i = 0; i < 3; i++)
        for (var j = 0; j < 3; j++)
        {
            var x = i / 2d;
            var y = j / 2d;
            points[i * 3 + j] = new(x, y, .15 * x * y + .003 * (x - .42 - (j == 2 ? bend : 0)));
        }
        double[] knots = [0, 0, 0, 1, 1, 1];
        return new(2, 2, points, knots, knots);
    }

    private static BSplineSurface SaddleSurface(double u, double v, double rotate, double offset)
    {
        var su = Square(u);
        var sv = Square(v);
        var points = new Point3d[9];
        for (var i = 0; i < 3; i++)
        for (var j = 0; j < 3; j++)
        {
            var x = i / 2d;
            var y = j / 2d;
            points[i * 3 + j] = new(x, y, .15 * x * y + .55 * ((x - u) * (y - v) + rotate * (su[i] - sv[j])) + offset);
        }
        double[] knots = [0, 0, 0, 1, 1, 1];
        return new(2, 2, points, knots, knots);

        static double[] Square(double center) => [center * center, center * (center - 1), (1 - center) * (1 - center)];
    }

    private static BSplineSurface ValleySurface(double center, double bend, double offset)
    {
        var line = new BernsteinSurfacePolynomial(1, 2, [-center, -center, -center - bend, 1 - center, 1 - center, 1 - center - bend]);
        var squared = line.Multiply(line);
        var points = new Point3d[(squared.DegreeU + 1) * (squared.DegreeV + 1)];
        for (var i = 0; i <= squared.DegreeU; i++)
        for (var j = 0; j <= squared.DegreeV; j++)
        {
            var x = (double)i / squared.DegreeU;
            var y = (double)j / squared.DegreeV;
            var at = i * (squared.DegreeV + 1) + j;
            points[at] = new(x, y, .15 * x * y + .55 * squared.Coefficients[at] + offset);
        }
        return new(squared.DegreeU, squared.DegreeV, points, BernsteinPolynomial.UnitKnots(squared.DegreeU + 1),
            BernsteinPolynomial.UnitKnots(squared.DegreeV + 1));
    }

    private static BSplineSurface MeetingSurface(double u, double v)
    {
        double[] cross = [u * u, u * (u - 1), (1 - u) * (1 - u)];
        var line = new BernsteinSurfacePolynomial(0, 1, [-v, 1 - v]);
        var squared = line.Multiply(line);
        var fourth = squared.Multiply(squared);
        var points = new Point3d[15];
        for (var i = 0; i < 3; i++)
        for (var j = 0; j < 5; j++)
        {
            var x = i / 2d;
            var y = j / 4d;
            points[i * 5 + j] = new(x, y, .15 * x * y + .55 * cross[i] - .16 * fourth.Coefficients[j]);
        }
        return new(2, 4, points, BernsteinPolynomial.UnitKnots(3), BernsteinPolynomial.UnitKnots(5));
    }
}
