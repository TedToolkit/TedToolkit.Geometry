namespace TedToolkit.Geometry.Tests;

internal sealed class ClosedQuadricSectionTests
{
    private const double Tolerance = 1e-8;
    private static readonly Bounds2d Broad = new(-2, -2, 2, 2);
    private static readonly Bounds2d Square = new(-1, -1, 1, 1);

    [Test]
    [Arguments("quadric-sphere-tiny", 1, 0)]
    [Arguments("quadric-sphere-tilted-tiny", 1, 0)]
    [Arguments("quadric-sphere-touch", 0, 1)]
    [Arguments("quadric-sphere-near-touch", 0, 1)]
    [Arguments("quadric-sphere-apart", 0, 0)]
    [Arguments("quadric-sphere-bounded", 1, 0)]
    [Arguments("quadric-paraboloid-tiny", 1, 0)]
    [Arguments("quadric-paraboloid-touch", 0, 1)]
    [Arguments("quadric-paraboloid-apart", 0, 0)]
    [Arguments("quadric-paraboloid-stripe", 2, 0)]
    [Arguments("quadric-paraboloid-window", 1, 0)]
    [Arguments("quadric-tilted-ellipse", 1, 0)]
    public async Task Should_match_the_pinned_closed_plane_sections_with_both_uv_lifts(string name, int curves, int points)
    {
        var expected = (await SplineImplicitFieldTests.ReadObservations())[name];
        await Assert.That((int)expected[0]).IsEqualTo(curves);
        await Assert.That((int)expected[1]).IsEqualTo(points);
        var (first, second) = Input(name);
        await Assert.That(SurfaceIntersections.TryIntersectSplineTraces(first, second, Tolerance, out var traced)).IsTrue();
        await Assert.That(traced!.Curves.Length).IsEqualTo(curves);
        await Assert.That(traced.Points.Length).IsEqualTo(points);
        await Assert.That(traced.Junctions.Length).IsEqualTo((int)expected[2]);

        var unpaired = traced.Curves.ToArray().ToList();
        var at = 3;
        for (var curveIndex = 0; curveIndex < curves; curveIndex++)
        {
            var closed = expected[at++] == 1;
            var diameter = expected[at++];
            var count = (int)expected[at++];
            var start = ReadPoint(expected, at);
            var end = ReadPoint(expected, at + 7 * (count - 1));
            var selected = closed ? unpaired[0] : unpaired.MinBy(curve => EndpointDistance(curve, start, end))!;
            unpaired.Remove(selected);
            var range = new ParameterInterval(selected.Curve.DomainStart, selected.Curve.DomainEnd);
            await Assert.That(selected.Curve.Weights.IsEmpty).IsFalse();
            await Assert.That(selected.Curve.Knots.SequenceEqual(selected.FirstParameters.Knots)).IsTrue();
            await Assert.That(selected.Curve.Knots.SequenceEqual(selected.SecondParameters.Knots)).IsTrue();
            await Assert.That(selected.IsTangent).IsFalse();
            await Assert.That(selected.MaximumSampledDeviation).IsLessThanOrEqualTo(Tolerance);
            var closure = selected.Curve.Evaluate(range.Min).OffsetFrom(selected.Curve.Evaluate(range.Max)).Length;
            await Assert.That(closure < 1e-12).IsEqualTo(closed);
            if (!closed)
            {
                await Assert.That(selected.Curve.Evaluate(range.Min).OffsetFrom(start).Length).IsLessThanOrEqualTo(3e-8);
                await Assert.That(selected.Curve.Evaluate(range.Max).OffsetFrom(end).Length).IsLessThanOrEqualTo(3e-8);
            }

            var samples = new Point3d[129];
            for (var i = 0; i < samples.Length; i++)
            {
                var t = range.Evaluate((double)i / (samples.Length - 1));
                samples[i] = selected.Curve.Evaluate(t);
                var uv = selected.FirstParameters.Evaluate(t);
                var st = selected.SecondParameters.Evaluate(t);
                await Assert.That(LiftGap(first, second, samples[i], new(uv.X, uv.Y), new(st.X, st.Y)))
                    .IsLessThanOrEqualTo(Tolerance);
                if (i == samples.Length / 2)
                {
                    var a = first.Surface.EvaluateWithDerivatives(uv.X, uv.Y);
                    var b = second.Surface.EvaluateWithDerivatives(st.X, st.Y);
                    var directed = a.DerivativeU.Cross(a.DerivativeV).Cross(b.DerivativeU.Cross(b.DerivativeV));
                    await Assert.That(directed.Dot(selected.Curve.EvaluateWithDerivative(t).Derivative)).IsGreaterThan(0);
                }
            }
            var observedDiameter = samples.Max(p => samples.Max(q => p.OffsetFrom(q).Length));
            if (diameter < 1e-5)
            {
                await Assert.That(observedDiameter).IsEqualTo(diameter).Within(3e-9);
                await Assert.That(observedDiameter).IsGreaterThan(1.8e-7);
            }
            else
                await Assert.That(observedDiameter).IsEqualTo(diameter).Within(2e-3 * diameter);

            for (var referenceIndex = 0; referenceIndex < count; referenceIndex++, at += 7)
            {
                var witness = ReadPoint(expected, at);
                var located = selected.Curve.DropPoint(witness, new(), range).Solution;
                var gap = located?.Distance ?? samples.Min(p => p.OffsetFrom(witness).Length);
                await Assert.That(gap).IsLessThanOrEqualTo(diameter < 1e-5 ? 3e-9 : 3e-8);
            }
        }

        for (var i = 0; i < points; i++, at += 7)
        {
            var actual = traced.Points.Span[i];
            await Assert.That(actual.Point.OffsetFrom(ReadPoint(expected, at)).Length).IsLessThanOrEqualTo(1e-9);
            await Assert.That(LiftGap(first, second, actual.Point, actual.FirstParameters, actual.SecondParameters))
                .IsLessThanOrEqualTo(Tolerance);
        }
        await Assert.That(at).IsEqualTo(expected.Length);
    }

    [Test]
    public async Task Should_keep_a_narrow_arc_cut_by_the_plane_rectangle()
    {
        const double radius = .6;
        const double lowerX = radius - 1e-8;
        var plane = Flat(radius * radius, new(lowerX, -.001, radius + 1e-8, .001));
        var paraboloid = Bowl(Square);
        await Assert.That(SurfaceIntersections.TryIntersectSplineTraces(plane, paraboloid, Tolerance, out var traced)).IsTrue();
        await Assert.That(traced!.Points.Length).IsEqualTo(0);
        await Assert.That(traced.Curves.Length).IsEqualTo(1);
        var curve = traced.Curves.Span[0].Curve;
        var a = curve.Evaluate(curve.DomainStart);
        var b = curve.Evaluate(curve.DomainEnd);
        var edgeY = Math.Sqrt((radius - lowerX) * (radius + lowerX));
        await Assert.That(a.X).IsEqualTo(lowerX).Within(2e-13);
        await Assert.That(b.X).IsEqualTo(lowerX).Within(2e-13);
        await Assert.That(Math.Abs(a.Y - b.Y)).IsEqualTo(2 * edgeY).Within(2e-10);
    }

    private static (PreparedSplineIntersectionPatch First, PreparedSplineIntersectionPatch Second) Input(string name)
    {
        if (name.StartsWith("quadric-sphere", StringComparison.Ordinal))
        {
            var bounded = name == "quadric-sphere-bounded";
            var sphere = Sphere(bounded
                ? new Bounds2d(Math.PI / 12, Math.PI / 36, .4 * Math.PI, 17 * Math.PI / 36)
                : new Bounds2d(0, -Math.PI / 2, Math.Tau, Math.PI / 2));
            var plane = name switch
            {
                "quadric-sphere-tiny" => Flat(1 - 5e-15, Broad),
                "quadric-sphere-tilted-tiny" => SurfaceIntersections.PrepareAnalyticIntersectionPatch(new PlanarSurface3d(
                    default(Point3d).Along(new(.36, -.48, .8), 1 - 5e-15), new(.8, .6, 0), new(-.48, .64, .6)), Broad),
                "quadric-sphere-touch" => Flat(1, Broad),
                "quadric-sphere-near-touch" => Flat(1 + 2e-10, Broad),
                "quadric-sphere-apart" => Flat(1.1, Broad),
                _ => Flat(.3, Broad),
            };
            return bounded ? (sphere, plane) : (plane, sphere);
        }

        return name switch
        {
            "quadric-paraboloid-tiny" => (Flat(1e-14, Broad), Bowl(Square)),
            "quadric-paraboloid-touch" => (Bowl(Square), Flat(0, Broad)),
            "quadric-paraboloid-apart" => (Flat(-.1, Broad), Bowl(Square)),
            "quadric-paraboloid-stripe" => (Flat(.36, new(.15, -2, .3, 2)), Bowl(Square)),
            "quadric-paraboloid-window" => (Bowl(new(-.2, -.15, .8, .9)), Flat(.36, Broad)),
            _ => (SurfaceIntersections.PrepareAnalyticIntersectionPatch(
                new PlanarSurface3d(new(.05, -.15, .24), new(.8, .6, 0), new(-.6, .8, .25)), Broad), Bowl(Square, 2, .5)),
        };
    }

    private static PreparedSplineIntersectionPatch Sphere(Bounds2d bounds) =>
        SurfaceIntersections.PrepareAnalyticIntersectionPatch(
            SurfaceSplineForm.CreateOnOwnArcs(new SphereFaceLabel(Frame3d.Identity, 1), bounds));

    private static PreparedSplineIntersectionPatch Flat(double z, Bounds2d domain) =>
        SurfaceIntersections.PrepareAnalyticIntersectionPatch(new PlanarSurface3d(new(0, 0, z), new(1, 0, 0), new(0, 1, 0)), domain);

    private static PreparedSplineIntersectionPatch Bowl(Bounds2d domain, double sx = 1, double sy = 1)
    {
        var a = domain.U;
        var b = domain.V;
        double[] x = [a.Min * a.Min, a.Min * a.Max, a.Max * a.Max];
        double[] y = [b.Min * b.Min, b.Min * b.Max, b.Max * b.Max];
        var points = new Point3d[9];
        for (var i = 0; i < 3; i++)
        for (var j = 0; j < 3; j++)
            points[i * 3 + j] = new(a.Evaluate(i / 2d), b.Evaluate(j / 2d), sx * x[i] + sy * y[j]);
        return SurfaceIntersections.PrepareSplineIntersectionPatch(new BSplineSurface(2, 2, points,
            [a.Min, a.Min, a.Min, a.Max, a.Max, a.Max], [b.Min, b.Min, b.Min, b.Max, b.Max, b.Max]));
    }

    private static double EndpointDistance(FittedSplineIntersectionTrace trace, Point3d a, Point3d b) =>
        trace.Curve.Evaluate(trace.Curve.DomainStart).OffsetFrom(a).Length + trace.Curve.Evaluate(trace.Curve.DomainEnd).OffsetFrom(b).Length;

    private static double LiftGap(PreparedSplineIntersectionPatch first, PreparedSplineIntersectionPatch second,
        Point3d point, Point2d uv, Point2d st)
    {
        var a = first.Surface.ActiveSurfaceBounds;
        var b = second.Surface.ActiveSurfaceBounds;
        if (!a.Contains(uv, 4e-15 * Math.Max(1, a.MaximumLength)) ||
            !b.Contains(st, 4e-15 * Math.Max(1, b.MaximumLength)))
            return double.PositiveInfinity;
        uv = a.Clamp(uv);
        st = b.Clamp(st);
        return Math.Max(first.Surface.Evaluate(uv.X, uv.Y).OffsetFrom(point).Length,
            second.Surface.Evaluate(st.X, st.Y).OffsetFrom(point).Length);
    }

    private static Point3d ReadPoint(double[] values, int at) => new(values[at], values[at + 1], values[at + 2]);
}
