namespace TedToolkit.Geometry.Tests;

internal sealed class QuadraticValleyTracingTests
{
    private const double Tolerance = 1e-6;
    private static readonly PlanarSurface3d Plane = new(default, new(1, 0, 0), new(0, 1, 0));
    private static readonly Bounds2d Unit = new(0, 0, 1, 1);

    [Test]
    [Arguments("valley-ruling")]
    [Arguments("valley-concave")]
    [Arguments("valley-curved")]
    [Arguments("valley-apart")]
    [Arguments("valley-split")]
    [Arguments("valley-partial-split")]
    [Arguments("valley-meeting")]
    [Arguments("valley-knot-ruling")]
    public async Task Should_match_pinned_valley_branches_and_chart_witnesses(string name)
    {
        var expected = (await SplineImplicitFieldTests.ReadObservations())[name];
        var (first, second) = PreparePair(name);
        await Assert.That(SurfaceIntersections.TryIntersectSplineTraces(first, second, Tolerance, out var result)).IsTrue();
        await Assert.That(result!.Curves.Length).IsEqualTo((int)expected[0]);
        await Assert.That(result.Points.Length).IsEqualTo(0);
        await Assert.That(result.Junctions.Length).IsEqualTo(name == "valley-meeting" ? 1 : 0);
        if (name == "valley-meeting")
        {
            var meeting = result.Junctions.Span[0];
            await Assert.That(meeting.Point.OffsetFrom(new(.45, .5, 0)).Length).IsLessThanOrEqualTo(5e-5);
        }

        var unmatched = result.Curves.ToArray().ToList();
        for (var at = 1; at < expected.Length;)
        {
            var tangent = expected[at++] == 3;
            var start = new Point3d(expected[at], expected[at + 1], expected[at + 2]);
            var piece = unmatched.MinBy(candidate => Math.Min(
                candidate.Curve.Evaluate(candidate.Curve.DomainStart).OffsetFrom(start).Length,
                candidate.Curve.Evaluate(candidate.Curve.DomainEnd).OffsetFrom(start).Length))!;
            unmatched.Remove(piece);
            await Assert.That(piece.IsTangent).IsEqualTo(tangent);
            await Assert.That(piece.IsCoincidentBoundary).IsFalse();
            await Assert.That(piece.MaximumSampledDeviation).IsLessThanOrEqualTo(Tolerance);
            var range = new ParameterInterval(piece.Curve.DomainStart, piece.Curve.DomainEnd);
            for (var i = 0; i < 5; i++, at += 7)
            {
                var point = new Point3d(expected[at], expected[at + 1], expected[at + 2]);
                var hit = piece.Curve.DropPoint(point, new(), range).Solution;
                await Assert.That(hit.HasValue).IsTrue();
                await Assert.That(hit!.Value.Distance).IsLessThanOrEqualTo(3 * Tolerance);
                var t = hit.Value.Parameters.Min;
                var a = piece.FirstParameters.Evaluate(t);
                var b = piece.SecondParameters.Evaluate(t);
                if (name != "valley-knot-ruling")
                    await Assert.That(new Point2d(a.X, a.Y).OffsetFrom(new(expected[at + 3], expected[at + 4])).Length)
                        .IsLessThanOrEqualTo(3 * Tolerance);
                await Assert.That(new Point2d(b.X, b.Y).OffsetFrom(new(expected[at + 5], expected[at + 6])).Length)
                    .IsLessThanOrEqualTo(3 * Tolerance);
                await CheckLift(first, a, point);
                await CheckLift(second, b, point);
            }
        }
    }

    [Test]
    public async Task Should_emit_a_tangent_ruling_from_only_one_cell_at_an_interior_knot()
    {
        var (round, plane) = PreparePair("valley-knot-ruling");
        var count = 0;
        foreach (var candidate in round.Pieces.ToArray())
        {
            await Assert.That(candidate.TryTraceImplicitCell(plane.AnalyticSupport!, Tolerance, out var trace)).IsTrue();
            foreach (var section in trace!.Sections.ToArray())
            {
                count++;
                await Assert.That(section.IsTangent).IsTrue();
                await Assert.That(section.Evaluate(section.SweepInterval.Midpoint).X)
                    .IsEqualTo(candidate.Surface.DomainU.Start).Within(1e-12);
            }
        }
        await Assert.That(count).IsEqualTo(1);
    }

    private static async Task CheckLift(PreparedSplineIntersectionPatch chart, Point3d uv, Point3d point)
    {
        var bounds = chart.Surface.ActiveSurfaceBounds;
        var parameters = new Point2d(uv.X, uv.Y);
        await Assert.That(bounds.Contains(parameters, 1e-12)).IsTrue();
        var inside = bounds.Clamp(parameters);
        await Assert.That(chart.Surface.Evaluate(inside.X, inside.Y).OffsetFrom(point).Length)
            .IsLessThanOrEqualTo(4 * Tolerance);
    }

    private static (PreparedSplineIntersectionPatch First, PreparedSplineIntersectionPatch Second) PreparePair(string name)
    {
        if (name == "valley-knot-ruling")
        {
            var form = SurfaceSplineForm.CreateOnOwnArcs(new CylinderFaceLabel(Frame3d.Identity, 1), new(0, 0, Math.Tau, 1));
            var plane = new PlanarSurface3d(new(0, 1, 0), new(1, 0, 0), new(0, 0, 1));
            return (SurfaceIntersections.PrepareAnalyticIntersectionPatch(form),
                SurfaceIntersections.PrepareAnalyticIntersectionPatch(plane, new(-.5, 0, .5, 1)));
        }

        BernsteinSurfacePolynomial factor = name switch
        {
            "valley-ruling" => new(1, 1, [-.35, -.35, .65, .65]),
            "valley-concave" => new(1, 1, [-.3, .7, -.45, .55]),
            "valley-curved" => new(1, 2, [-.3, -.3, -.6, .7, .7, .4]),
            "valley-partial-split" => new(1, 1, [-.2, -1.3, .8, -.3]),
            "valley-meeting" => new(1, 2, [-.45, -.45, -.45, .55, .55, .55]),
            _ => new(1, 1, [-.35, -.55, .65, .45]),
        };
        var squared = factor.Multiply(factor);
        var field = name switch
        {
            "valley-concave" => squared.Scale(-1),
            "valley-apart" => squared.Add(BernsteinSurfacePolynomial.Constant(1e-5)),
            "valley-split" => squared.Add(BernsteinSurfacePolynomial.Constant(-1e-6)),
            "valley-partial-split" => squared.Add(BernsteinSurfacePolynomial.Constant(-.01)),
            "valley-meeting" => squared.AddScaled(new(0, 4, [.0625, -.0625, .0625, -.0625, .0625]), -.16),
            _ => squared,
        };
        var u = field.DegreeU;
        var v = field.DegreeV;
        var controls = new Point3d[(u + 1) * (v + 1)];
        for (var i = 0; i <= u; i++)
        for (var j = 0; j <= v; j++)
        {
            var n = i * (v + 1) + j;
            controls[n] = new((double)i / u, (double)j / v, field.Coefficients[n]);
        }
        var chart = new BSplineSurface(u, v, controls, BernsteinPolynomial.UnitKnots(u + 1), BernsteinPolynomial.UnitKnots(v + 1));
        var crop = name == "valley-concave" ? new Bounds2d(.05, .02, .95, .95) : Unit;
        return (SurfaceIntersections.PrepareSplineIntersectionPatch(chart), SurfaceIntersections.PrepareAnalyticIntersectionPatch(Plane, crop));
    }
}
