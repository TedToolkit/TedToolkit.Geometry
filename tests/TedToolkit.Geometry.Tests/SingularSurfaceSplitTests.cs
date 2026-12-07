namespace TedToolkit.Geometry.Tests;

internal sealed class SingularSurfaceSplitTests
{
    [Test]
    [Arguments("single-crossing", 2)]
    [Arguments("two-crossings", 3)]
    [Arguments("near-tangent", 2)]
    [Arguments("rational", 2)]
    [Arguments("parallel-throughout", 1)]
    [Arguments("no-rise", 1)]
    [Arguments("near-end-tolerance", 1)]
    [Arguments("tangent-ignored", 1)]
    public async Task Should_match_pinned_cuts_and_both_parameter_traces(string name, int count)
    {
        var observations = await SolidCoreReference.ReadObservations("singular_surface_splits", "TEDTOOLKIT_SINGULAR_SURFACE_SPLITS_REFERENCE");
        var expected = observations[name];
        var (first, second, trace, tolerance) = Input(name);

        var pieces = SurfaceIntersections.SplitAtSingularPoints(first, second, trace, tolerance);

        await Assert.That(pieces.Length).IsEqualTo(count);
        await Assert.That(pieces.Length).IsEqualTo((int)expected[0]);
        if (count == 1)
            await Assert.That(ReferenceEquals(trace, pieces[0])).IsTrue();
        for (var i = 0; i < pieces.Length; i++)
        {
            var piece = pieces[i];
            var offset = 1 + 20 * i;
            await CompareCurve(piece.Curve, expected, offset);
            await CompareCurve(piece.FirstParameters, expected, offset + 6);
            await CompareCurve(piece.SecondParameters, expected, offset + 12);
            await Assert.That((int)piece.Kind).IsEqualTo((int)expected[offset + 18]);
            await Assert.That(piece.FirstLiftDeviationBound).IsGreaterThanOrEqualTo(expected[offset + 19]);
            await Assert.That(piece.FirstLiftDeviationBound).IsLessThanOrEqualTo(tolerance);
            await Assert.That(piece.SecondLiftDeviationBound).IsGreaterThanOrEqualTo(trace.SecondLiftDeviationBound);
            await Assert.That(piece.SecondLiftDeviationBound).IsLessThanOrEqualTo(tolerance);
            await CheckLifts(first, second, trace, piece);
            if (i > 0)
                await Assert.That(piece.Curve.DomainStart).IsEqualTo(pieces[i - 1].Curve.DomainEnd);
        }
    }

    [Test]
    public async Task Should_preserve_distinct_nearby_knots_in_a_rational_parameter_curve()
    {
        var (first, second, trace, tolerance) = Input("rational");
        double[] knots = [0, 0, .25, .25 + 1e-14, 2.5, 2.5];
        var controls = new Point3d[4];
        var weights = new double[4];
        for (var i = 0; i < controls.Length; i++)
        {
            controls[i] = trace.FirstParameters.Evaluate(knots[i + 1]);
            weights[i] = 1 + knots[i + 1] / 2.5;
        }
        trace = trace with { FirstParameters = new(1, controls, knots, weights) };

        var pieces = SurfaceIntersections.SplitAtSingularPoints(first, second, trace, tolerance);

        await Assert.That(pieces.Length).IsEqualTo(2);
        await Assert.That(pieces[0].FirstParameters.Knots.Contains(knots[2])).IsTrue();
        await Assert.That(pieces[0].FirstParameters.Knots.Contains(knots[3])).IsTrue();
        foreach (var piece in pieces)
            await CheckLifts(first, second, trace, piece);
    }

    [Test]
    [Arguments(true)]
    [Arguments(false)]
    public async Task Should_keep_the_original_triple_when_a_split_cannot_certify_one_lift(bool changeFirst)
    {
        var (first, second, trace, tolerance) = Input("single-crossing");
        // Keep the normal-angle trough on the second surface while invalidating one spatial correspondence.
        trace = changeFirst ? trace with { FirstParameters = Trace(.35, false) } : trace with
        {
            SecondParameters = new(1, [new(.05, .5, 0), new(.95, .5, 0)], [0, 0, 2.5, 2.5]),
        };

        var pieces = SurfaceIntersections.SplitAtSingularPoints(first, second, trace, tolerance);

        await Assert.That(pieces.Length).IsEqualTo(1);
        await Assert.That(ReferenceEquals(pieces[0], trace)).IsTrue();
    }

    [Test]
    public async Task Should_validate_shared_parameters_and_honor_cancellation()
    {
        var (first, second, trace, tolerance) = Input("single-crossing");
        await Assert.That(() => SurfaceIntersections.SplitAtSingularPoints(first, second, trace with
            { FirstParameters = trace.FirstParameters.Reparameterize(new(0, 1)) }, tolerance)).Throws<ArgumentException>();
        await Assert.That(() => SurfaceIntersections.SplitAtSingularPoints(first, second, trace, tolerance, new(true)))
            .Throws<OperationCanceledException>();
    }

    private static async Task CompareCurve(BSplineCurve curve, double[] expected, int offset)
    {
        await Assert.That(curve.DomainStart).IsEqualTo(expected[offset]).Within(5e-11);
        await Assert.That(curve.DomainEnd).IsEqualTo(expected[offset + 1]).Within(5e-11);
        var start = curve.Evaluate(curve.DomainStart);
        var end = curve.Evaluate(curve.DomainEnd);
        await Assert.That(start.X).IsEqualTo(expected[offset + 2]).Within(5e-11);
        await Assert.That(start.Y).IsEqualTo(expected[offset + 3]).Within(5e-11);
        await Assert.That(end.X).IsEqualTo(expected[offset + 4]).Within(5e-11);
        await Assert.That(end.Y).IsEqualTo(expected[offset + 5]).Within(5e-11);
    }

    private static async Task CheckLifts(BSplineSurface first, BSplineSurface second, SplineSurfaceIntersectionCurve source,
        SplineSurfaceIntersectionCurve piece)
    {
        var range = new ParameterInterval(piece.Curve.DomainStart, piece.Curve.DomainEnd);
        for (var i = 0; i <= 16; i++)
        {
            var t = range.Evaluate(i / 16d);
            var p = piece.Curve.Evaluate(t);
            var a = piece.FirstParameters.Evaluate(t);
            var b = piece.SecondParameters.Evaluate(t);
            await Assert.That(p.OffsetFrom(source.Curve.Evaluate(t)).Length).IsLessThanOrEqualTo(1e-14);
            await Assert.That(a.OffsetFrom(source.FirstParameters.Evaluate(t)).Length).IsLessThanOrEqualTo(1e-14);
            await Assert.That(b.OffsetFrom(source.SecondParameters.Evaluate(t)).Length).IsLessThanOrEqualTo(1e-14);
            await Assert.That(first.Evaluate(a.X, a.Y).OffsetFrom(p).Length).IsLessThanOrEqualTo(piece.FirstLiftDeviationBound);
            await Assert.That(second.Evaluate(b.X, b.Y).OffsetFrom(p).Length).IsLessThanOrEqualTo(piece.SecondLiftDeviationBound);
        }
    }

    private static (BSplineSurface First, BSplineSurface Second, SplineSurfaceIntersectionCurve Trace, double Tolerance) Input(string name)
    {
        double[] heights = name switch
        {
            "two-crossings" => [.1875, -.3125, .1875],
            "parallel-throughout" => [0, 0],
            "no-rise" => [-.0002, .0003],
            "near-end-tolerance" => [-.05, .95],
            _ => [-.4, .6],
        };
        var kind = name switch
        {
            "near-tangent" => SplineSectionKind.NearTangent,
            "tangent-ignored" => SplineSectionKind.Tangent,
            _ => SplineSectionKind.Crossing,
        };
        var rational = name == "rational";
        return (Patch([0, 0], reversed: true), Patch(heights, reversed: false),
            new(Trace(.5, rational), Trace(.25, rational), Trace(.5, rational), 2e-8, 3e-8, kind),
            name == "near-end-tolerance" ? .01 : 1e-6);
    }

    private static BSplineCurve Trace(double y, bool rational) =>
        new(1, [new(0, y, 0), new(1, y, 0)], [0, 0, 2.5, 2.5], rational ? [1, 2] : []);

    private static BSplineSurface Patch(double[] heights, bool reversed)
    {
        var degree = heights.Length - 1;
        var control = new Point3d[2 * heights.Length];
        for (var i = 0; i < heights.Length; i++)
        {
            var x = i / (double)degree;
            control[2 * i] = new(x, reversed ? 1 : 0, -heights[i] / 2);
            control[2 * i + 1] = new(x, reversed ? -1 : 1, heights[i] / 2);
        }
        var knots = new double[2 * heights.Length];
        knots.AsSpan(heights.Length).Fill(1);
        return new(degree, 1, control, knots, [0, 0, 1, 1]);
    }
}
