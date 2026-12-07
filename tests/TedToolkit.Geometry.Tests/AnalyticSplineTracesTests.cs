namespace TedToolkit.Geometry.Tests;

internal sealed class AnalyticSplineTracesTests
{
    private const double Tolerance = 1e-6;
    private static readonly PlanarSurface3d Plane = new(default, new(1, 0, 0), new(0, 1, 0));
    private static readonly Bounds2d Broad = new(-2, -2, 2, 2);

    [Test]
    [Arguments("pair-clipped-loop")]
    [Arguments("pair-clipped-loop-reversed")]
    [Arguments("pair-touch")]
    [Arguments("pair-saddle")]
    [Arguments("pair-cylinder")]
    [Arguments("pair-cylinder-clipped")]
    [Arguments("pair-sphere-pole")]
    [Arguments("pair-collapsed-branch")]
    [Arguments("pair-collapsed-touch")]
    public async Task Should_match_pinned_bounded_analytic_sections_and_both_lifts(string name)
    {
        var expected = (await SplineImplicitFieldTests.ReadObservations())[name];
        var (a, b) = Input(name);
        await Assert.That(SurfaceIntersections.TryIntersectSplineTraces(a, b, Tolerance, out var result)).IsTrue();
        var pieces = result!.Curves.ToArray();
        await Assert.That(pieces.Length).IsEqualTo((int)expected[0]);
        await Assert.That(result.Points.Length).IsEqualTo((int)expected[1]);
        await Assert.That(result.Junctions.Length).IsEqualTo((int)expected[2]);
        foreach (var piece in pieces)
        {
            await Assert.That(piece.Curve.Knots.SequenceEqual(piece.FirstParameters.Knots)).IsTrue();
            await Assert.That(piece.Curve.Knots.SequenceEqual(piece.SecondParameters.Knots)).IsTrue();
            await Assert.That(piece.MaximumSampledDeviation).IsLessThanOrEqualTo(Tolerance);
            var range = new ParameterInterval(piece.Curve.DomainStart, piece.Curve.DomainEnd);
            for (var j = 0; j <= 40; j++)
            {
                var t = range.Evaluate(j / 40d);
                var (point, tangent) = piece.Curve.EvaluateWithDerivative(t);
                var first = piece.FirstParameters.Evaluate(t);
                var second = piece.SecondParameters.Evaluate(t);
                var q = new Point2d(first.X, first.Y);
                var r = new Point2d(second.X, second.Y);
                await CheckLifts(a, b, point, q, r);
                if (name is "pair-clipped-loop" or "pair-clipped-loop-reversed" or "pair-cylinder" or "pair-cylinder-clipped")
                {
                    var va = a.Surface.EvaluateWithDerivatives(a.Surface.ActiveSurfaceBounds.U.Clamp(q.X), a.Surface.ActiveSurfaceBounds.V.Clamp(q.Y));
                    var vb = b.Surface.EvaluateWithDerivatives(b.Surface.ActiveSurfaceBounds.U.Clamp(r.X), b.Surface.ActiveSurfaceBounds.V.Clamp(r.Y));
                    await Assert.That(tangent.Dot(va.DerivativeU.Cross(va.DerivativeV).Cross(vb.DerivativeU.Cross(vb.DerivativeV))))
                        .IsGreaterThan(0);
                }
            }
        }

        var column = 3;
        var curves = (int)(expected[0] + expected[1]);
        var comparePlaneCharts = !name.StartsWith("pair-cylinder", StringComparison.Ordinal) && name != "pair-sphere-pole";
        for (var i = 0; i < curves; i++)
        {
            var rawKind = expected[column++];
            for (var j = 0; j < 6; j++, column += 7)
            {
                var point = new Point3d(expected[column], expected[column + 1], expected[column + 2]);
                SurfaceIntersectionSample observed;
                if (rawKind == 1)
                    observed = result.Points.Span[0];
                else
                    observed = ClosestWitness(pieces, point);
                await Assert.That(observed.Point.OffsetFrom(point).Length).IsLessThanOrEqualTo(4 * Tolerance);
                await CheckLifts(a, b, observed.Point, observed.FirstParameters, observed.SecondParameters);
                if (comparePlaneCharts)
                {
                    await Assert.That(observed.FirstParameters.OffsetFrom(new(expected[column + 3], expected[column + 4])).Length)
                        .IsLessThanOrEqualTo(4 * Tolerance);
                    await Assert.That(observed.SecondParameters.OffsetFrom(new(expected[column + 5], expected[column + 6])).Length)
                        .IsLessThanOrEqualTo(4 * Tolerance);
                }
            }
        }
        foreach (var q in result.Junctions.ToArray())
        {
            await Assert.That(q.Point.OffsetFrom(new(expected[column], expected[column + 1], expected[column + 2])).Length)
                .IsLessThanOrEqualTo(Tolerance);
            await CheckLifts(a, b, q.Point, q.FirstParameters, q.SecondParameters);
            column += 3;
        }
        if (name == "pair-cylinder")
        {
            var piece = pieces[0];
            var end = piece.Curve.DomainEnd;
            await Assert.That(piece.Curve.Evaluate(0).OffsetFrom(piece.Curve.Evaluate(end)).Length).IsLessThanOrEqualTo(Tolerance);
            await Assert.That(Math.Abs(piece.SecondParameters.Evaluate(0).X - piece.SecondParameters.Evaluate(end).X))
                .IsEqualTo(b.Surface.ActiveSurfaceBounds.Width).Within(1e-8);
        }
    }

    [Test]
    public async Task Should_keep_two_branches_through_a_strip_narrower_than_the_sampling_step()
    {
        const double u0 = .23123;
        const double u1 = .23163;
        var a = SurfaceIntersections.PrepareSplineIntersectionPatch(Bowl(-.36));
        var b = SurfaceIntersections.PrepareAnalyticIntersectionPatch(Plane, new(u0, -.9, u1, .9));
        await Assert.That(SurfaceIntersections.TryIntersectSplineTraces(a, b, Tolerance, out var result)).IsTrue();
        await Assert.That(result!.Curves.Length).IsEqualTo(2);
        foreach (var piece in result.Curves.ToArray())
        {
            var start = piece.Curve.Evaluate(0);
            var end = piece.Curve.Evaluate(piece.Curve.DomainEnd);
            await Assert.That(Math.Min(start.X, end.X)).IsEqualTo(u0).Within(1e-10);
            await Assert.That(Math.Max(start.X, end.X)).IsEqualTo(u1).Within(1e-10);
        }
    }

    private static SurfaceIntersectionSample ClosestWitness(FittedSplineIntersectionTrace[] pieces, Point3d target)
    {
        var best = double.PositiveInfinity;
        var answer = default(SurfaceIntersectionSample);
        foreach (var piece in pieces)
        {
            var hit = piece.Curve.DropPoint(target, new(), new(piece.Curve.DomainStart, piece.Curve.DomainEnd)).Solution;
            if (hit is not { } located || located.Distance >= best)
                continue;
            best = located.Distance;
            var t = located.Parameters.Min;
            var a = piece.FirstParameters.Evaluate(t);
            var b = piece.SecondParameters.Evaluate(t);
            answer = new(piece.Curve.Evaluate(t), new(a.X, a.Y), new(b.X, b.Y));
        }
        return double.IsFinite(best) ? answer : throw new InvalidOperationException("No fitted branch could be queried.");
    }

    private static async Task CheckLifts(PreparedSplineIntersectionPatch a, PreparedSplineIntersectionPatch b, Point3d point, Point2d uv, Point2d st)
    {
        var first = a.Surface.ActiveSurfaceBounds;
        var second = b.Surface.ActiveSurfaceBounds;
        await Assert.That(first.Contains(uv, 1e-12)).IsTrue();
        await Assert.That(second.Contains(st, 1e-12)).IsTrue();
        uv = first.Clamp(uv);
        st = second.Clamp(st);
        await Assert.That(a.Surface.Evaluate(uv.X, uv.Y).OffsetFrom(point).Length).IsLessThanOrEqualTo(1.1 * Tolerance);
        await Assert.That(b.Surface.Evaluate(st.X, st.Y).OffsetFrom(point).Length).IsLessThanOrEqualTo(1.1 * Tolerance);
    }

    private static (PreparedSplineIntersectionPatch First, PreparedSplineIntersectionPatch Second) Input(string name)
    {
        if (name is "pair-cylinder" or "pair-cylinder-clipped")
        {
            var bounds = name == "pair-cylinder" ? new Bounds2d(0, 0, Math.Tau, 1)
                : new(Math.PI / 12, 0, 4 * Math.PI / 9, 1);
            var form = SurfaceSplineForm.CreateOnOwnArcs(new CylinderFaceLabel(Frame3d.Identity, 1), bounds);
            return (SurfaceIntersections.PrepareSplineIntersectionPatch(Level(.2)), SurfaceIntersections.PrepareAnalyticIntersectionPatch(form));
        }
        if (name == "pair-sphere-pole")
        {
            var form = SurfaceSplineForm.CreateOnOwnArcs(new SphereFaceLabel(Frame3d.Identity, 1), new(0, -Math.PI / 2, Math.Tau, Math.PI / 2));
            return (SurfaceIntersections.PrepareSplineIntersectionPatch(Level(1)), SurfaceIntersections.PrepareAnalyticIntersectionPatch(form));
        }
        if (name is "pair-collapsed-branch" or "pair-collapsed-touch")
        {
            var w = Math.Sqrt(.5);
            var strip = new BSplineSurface(2, 1, [default, new(1, 0, 1), default, new(1, 1, 1), default, new(0, 1, 1)],
                [0, 0, 0, 1, 1, 1], [0, 0, 1, 1], [1, 1, w, w, 1, 1]);
            var slicing = new PlanarSurface3d(default, new(w, name == "pair-collapsed-branch" ? w : -w, 0), new(0, 0, 1));
            return (SurfaceIntersections.PrepareSplineIntersectionPatch(strip), SurfaceIntersections.PrepareAnalyticIntersectionPatch(slicing, Broad));
        }

        var polynomial = name switch
        {
            "pair-touch" => Bowl(0),
            "pair-saddle" => new BSplineSurface(1, 1, [new(0, 0, .195), new(0, 1, -.105), new(1, 0, -.455), new(1, 1, .245)],
                [0, 0, 1, 1], [0, 0, 1, 1]),
            _ => Bowl(-.36),
        };
        var chart = SurfaceIntersections.PrepareSplineIntersectionPatch(polynomial);
        var crop = name.StartsWith("pair-clipped-loop", StringComparison.Ordinal) ? new Bounds2d(.15, -.9, .3, .9) : Broad;
        var plane = SurfaceIntersections.PrepareAnalyticIntersectionPatch(Plane, crop);
        return name.EndsWith("reversed", StringComparison.Ordinal) ? (plane, chart) : (chart, plane);
    }

    private static BSplineSurface Level(double z) =>
        new PlanarSurface3d(new(0, 0, z), new(1, 0, 0), new(0, 1, 0)).CreatePatch(Broad);

    private static BSplineSurface Bowl(double elevation)
    {
        double[] q = [1, -1, 1];
        var points = new Point3d[9];
        for (var i = 0; i < 3; i++)
        for (var j = 0; j < 3; j++)
            points[i * 3 + j] = new(i - 1, j - 1, elevation + q[i] + q[j]);
        return new(2, 2, points, [-1, -1, -1, 1, 1, 1], [-1, -1, -1, 1, 1, 1]);
    }
}
