namespace TedToolkit.Geometry.Tests.BSplineCurveTests;

internal sealed class IntersectionThroughPointTests
{
    /// <summary>Compares the control polygons and expanded knots for each supported native edit case.</summary>
    [Test]
    [Arguments("middle", 1, .45, .45, .1)]
    [Arguments("interior-low", 3, .9996, 1.0001, .12)]
    [Arguments("interior-high", 3, 1.0004, 1.0001, .12)]
    [Arguments("near-start", 1, .0001, -.002, .06)]
    [Arguments("before-near", 1, -.0001, -.002, .06)]
    [Arguments("near-end", 1, .9998, 1.004, .06)]
    [Arguments("after-near", 1, 1.0002, 1.004, .06)]
    [Arguments("extend-start", 1, -.2, -.18, .02)]
    [Arguments("local", 4, 1.35, 1.35, -.06)]
    public async Task Should_match_the_pinned_intersection_span_edit(string scenario, int spans, double proposed,
        double x, double y)
    {
        var expected = (await Reference())[scenario];
        var original = Line(spans);
        var target = new Point3d(x, y, 0);
        Vector3d? tangent = scenario == "middle" ? new(1, .2, 0) : null;
        var edited = original.TrySetIntersectionThroughPoint(target, proposed, out var curve, out var parameter, tangent);
        await Assert.That(edited).IsTrue();
        await Assert.That(parameter).IsEqualTo(expected[1]).Within(1e-14);
        await CompareCurve(curve, expected);
        await Assert.That(curve.Evaluate(parameter)).IsEqualTo(target);
        await Assert.That(curve.DomainStart).IsEqualTo(original.DomainStart);
        await Assert.That(curve.DomainEnd).IsEqualTo(original.DomainEnd);
        if (scenario == "local")
            foreach (var outside in new[] { 0, .5, 1, 2, 2.75, 4 })
                await Assert.That(curve.Evaluate(outside)).IsEqualTo(original.Evaluate(outside));
    }

    /// <summary>Extends at either end symmetrically, retaining the old endpoint at an interior knot.</summary>
    [Test]
    public async Task Should_extend_the_upper_end_without_inserting_an_out_of_domain_knot()
    {
        var reference = await Reference();
        await Assert.That(reference["extend-end"][0]).IsEqualTo(-1d);
        var line = Line(1);
        var target = new Point3d(1.18, .02, 0);
        var edited = line.TrySetIntersectionThroughPoint(target, 1.2, out var curve, out var station);
        await Assert.That(edited).IsTrue();
        await Assert.That(station).IsEqualTo(1d);
        await Assert.That(curve.Evaluate(station)).IsEqualTo(target);
        await Assert.That(curve.Evaluate(0)).IsEqualTo(line.Evaluate(0));
        var retained = 1 - reference["extend-start"][6];
        await Assert.That(curve.Knots[4]).IsEqualTo(retained).Within(1e-14);
        await Assert.That(curve.Evaluate(curve.Knots[4])).IsEqualTo(line.Evaluate(1));
    }

    /// <summary>Refuses a rational input just as the pinned cubic intersection routine does.</summary>
    [Test]
    public async Task Should_refuse_an_unsuitable_source_curve()
    {
        var expected = (await Reference())["rational"];
        var polynomial = Line(1);
        var rational = new BSplineCurve(3, polynomial.ControlPoints, polynomial.Knots, [.5, .7, 1.4, 2]);
        var edited = rational.TrySetIntersectionThroughPoint(new(.55, .1, 0), .45, out var curve, out var station);
        await Assert.That(edited).IsEqualTo(expected[0] == 1);
        await Assert.That(ReferenceEquals(curve, rational)).IsTrue();
        await Assert.That(station).IsEqualTo(.45);
    }

    /// <summary>Compares the three synchronized curves and verifies both lifts throughout the edited spans.</summary>
    [Test]
    [Arguments("paired", 1d)]
    [Arguments("scaled-pair", 2d)]
    public async Task Should_update_both_uv_curves_using_their_own_chart_scale(string scenario, double scale)
    {
        var reference = await Reference();
        var (curve, first, second) = Pair(scale);
        var target = new SurfaceIntersectionSample(new(.47, 0, 0), new(.47, 0), new(.47 / scale, 0));
        var success = SurfaceIntersections.TrySetSplineSectionThroughPoint(curve, first, second, target, .4,
            out var result, new(1, 0, 0));
        await Assert.That(success).IsTrue();
        var update = result!;
        await Assert.That(update.Parameter).IsEqualTo(.4);
        await CompareCurve(update.Curve, reference[$"{scenario}-spatial"]);
        await CompareCurve(update.FirstTrace.ParameterCurve, reference[$"{scenario}-first"]);
        if (scale == 1)
            await CompareCurve(update.SecondTrace.ParameterCurve, reference[$"{scenario}-second"]);
        else
        {
            await Assert.That(update.SecondTrace.ParameterCurve.ControlPoints[1].X)
                .IsEqualTo(update.FirstTrace.ParameterCurve.ControlPoints[1].X / scale).Within(1e-14);
            await Assert.That(update.SecondTrace.ParameterCurve.ControlPoints[1].X)
                .IsLessThan(reference[$"{scenario}-second"][14]);
        }
        await Assert.That(update.FirstTrace.EvaluateUv(update.Parameter)).IsEqualTo(target.FirstParameters);
        await Assert.That(update.SecondTrace.EvaluateUv(update.Parameter)).IsEqualTo(target.SecondParameters);
        for (var i = 0; i <= 40; i++)
        {
            var t = i / 40d;
            var point = update.Curve.Evaluate(t);
            await Assert.That(update.FirstTrace.Evaluate(t).OffsetFrom(point).Length).IsLessThan(1e-13);
            await Assert.That(update.SecondTrace.Evaluate(t).OffsetFrom(point).Length).IsLessThan(1e-13);
        }
    }

    /// <summary>Leaves all input splines untouched when a target has no compatible UV pair.</summary>
    [Test]
    public async Task Should_reject_inconsistent_lifts_and_mismatched_knots()
    {
        var (curve, first, second) = Pair(2);
        var target = new SurfaceIntersectionSample(new(.47, 0, 0), new(.47, 0), new(.47, 0));
        var success = SurfaceIntersections.TrySetSplineSectionThroughPoint(curve, first, second, target, .4, out var edit);
        await Assert.That(success).IsFalse();
        await Assert.That(edit).IsNull();

        target = target with { SecondParameters = new(.235, 0) };
        var mismatched = new CurveOnSurface(second.Surface, second.ParameterCurve.InsertKnot(.55));
        success = SurfaceIntersections.TrySetSplineSectionThroughPoint(curve, first, mismatched, target, .4, out edit);
        await Assert.That(success).IsFalse();
        await Assert.That(edit).IsNull();
        await Assert.That(curve.Knots.Length).IsEqualTo(8);
        await Assert.That(first.ParameterCurve.Knots.Length).IsEqualTo(8);
        await Assert.That(second.ParameterCurve.Knots.Length).IsEqualTo(8);
    }

    private static async Task CompareCurve(BSplineCurve actual, double[] expected)
    {
        await Assert.That(expected[0]).IsEqualTo(1d);
        await Assert.That(actual.ControlPoints.Length).IsEqualTo((int)expected[2]);
        var offset = 4;
        var knots = new List<double>();
        for (var i = 0; i < (int)expected[3]; i++, offset += 2)
            knots.AddRange(Enumerable.Repeat(expected[offset], (int)expected[offset + 1]));
        await Assert.That(actual.Knots.Length).IsEqualTo(knots.Count);
        for (var i = 0; i < knots.Count; i++)
            await Assert.That(actual.Knots[i]).IsEqualTo(knots[i]).Within(1e-14);
        for (var i = 0; i < actual.ControlPoints.Length; i++, offset += 4)
        {
            var control = new Point3d(expected[offset], expected[offset + 1], expected[offset + 2]);
            await Assert.That(actual.ControlPoints[i].OffsetFrom(control).Length).IsLessThan(1e-13);
        }
    }

    private static (BSplineCurve Curve, CurveOnSurface First, CurveOnSurface Second) Pair(double scale)
    {
        var chart = new Bounds2d(-2, -2, 3, 3);
        var knots = new[] { -2d, -2, 3, 3 };
        var xy = new BSplineSurface(1, 1, [new(-2, -2, 0), new(-2, 3, 0), new(3, -2, 0), new(3, 3, 0)], knots, knots);
        var xz = new BSplineSurface(1, 1, [new(-2 * scale, 0, -2), new(-2 * scale, 0, 3),
            new(3 * scale, 0, -2), new(3 * scale, 0, 3)], knots, knots);
        var line = Line(1);
        return (line, new(xy, line, chart), new(xz, Line(1, 1 / scale), chart));
    }

    private static BSplineCurve Line(int spans, double scale = 1)
    {
        var points = Enumerable.Range(0, 3 * spans + 1).Select(i => new Point3d(i / 3d * scale, 0, 0)).ToArray();
        var knots = new List<double> { 0, 0, 0, 0 };
        for (var i = 1; i < spans; i++)
            knots.AddRange([i, i, i]);
        knots.AddRange([spans, spans, spans, spans]);
        return new(3, points, knots.ToArray());
    }

    private static Task<IReadOnlyDictionary<string, double[]>> Reference() =>
        SolidCoreReference.ReadObservations("intersection_through_point", "TEDTOOLKIT_INTERSECTION_THROUGH_POINT_REFERENCE");
}
