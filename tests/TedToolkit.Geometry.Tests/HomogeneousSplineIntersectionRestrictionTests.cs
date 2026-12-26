namespace TedToolkit.Geometry.Tests;

internal sealed class HomogeneousSplineIntersectionRestrictionTests
{
    /// <summary>Ports restriction_requires_positive_weights_after_clipping from the native SSI patch preparation.</summary>
    [Test]
    public async Task Should_prove_the_positive_right_quarter_of_a_signed_source_and_refuse_the_other_rectangles()
    {
        var source = CreateSignedSource();
        var domain = new Bounds2d(.75, 0, 1, 1);
        var exact = new HomogeneousSplineIntersectionRestriction(source, domain);
        double[] wanted = [.4375, .625, 1];
        for (var u = 0; u < wanted.Length; u++)
        for (var v = 0; v < 2; v++)
        {
            var control = exact.Controls[2 * u + v];
            await Assert.That(control.Nominal.Weight).IsEqualTo(wanted[u]);
            await Assert.That(control.Bounds.Weight.Low).IsGreaterThan(0d);
            await Assert.That(control.Bounds.Weight.Low).IsLessThanOrEqualTo(wanted[u]);
            await Assert.That(control.Bounds.Weight.High).IsGreaterThanOrEqualTo(wanted[u]);
        }

        var patch = SurfaceIntersections.PrepareHomogeneousSplineIntersectionPatch(source, domain);
        await Assert.That(ReferenceEquals(patch.HomogeneousSource, source)).IsTrue();
        await Assert.That(source.ControlPoints[2].Weight).IsEqualTo(-.5);
        await Assert.That(patch.Surface.ActiveSurfaceBounds).IsEqualTo(domain);
        await Assert.That(patch.Pieces.Length).IsEqualTo(1);
        await Assert.That(patch.Surface.Weights.SequenceEqual(new[] { .4375, .4375, .625, .625, 1d, 1d })).IsTrue();
        var piece = patch.Pieces.Span[0];
        await Assert.That(piece.ControlProof is not null).IsTrue();
        for (var i = 0; i <= 8; i++)
        for (var j = 0; j <= 8; j++)
        {
            var uv = new Point2d(.75 + i / 32d, j / 8d);
            var point = source.Evaluate(uv.X, uv.Y);
            await Assert.That(piece.ReadIntersectionHull().Contains(point, 1e-12)).IsTrue();
            await Assert.That(patch.EvaluateIntersectionSource(uv).OffsetFrom(point).Length).IsLessThanOrEqualTo(1e-12);
        }

        var distant = SurfaceIntersections.PrepareSplineIntersectionPatch(new BSplineSurface(1, 1,
            [new(0, 0, 2), new(0, 1, 2), new(2, 0, 2), new(2, 1, 2)], [0, 0, 1, 1], [0, 0, 1, 1]));
        await Assert.That(piece.ClassifyIntersectionWith(distant.Pieces.Span[0])).IsEqualTo(SplineIntersectionCellRelation.Separated);
        var separated = SurfaceIntersections.SearchSplinePatchSets([patch], [distant], 1e-8);
        await Assert.That(separated.Intersection is not null).IsTrue();
        var resolved = separated.Intersection!;
        await Assert.That(resolved.Curves.Length).IsEqualTo(0);
        await Assert.That(resolved.Points.Length).IsEqualTo(0);
        await Assert.That(separated.Statistics.CandidatePatchPairs).IsEqualTo(0L);

        await Assert.That(() => SurfaceIntersections.PrepareHomogeneousSplineIntersectionPatch(source, new(0, 0, .75, 1)))
            .Throws<ArithmeticException>();
        await Assert.That(() => SurfaceIntersections.PrepareHomogeneousSplineIntersectionPatch(source)).Throws<ArithmeticException>();
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_prove_the_positive_tensor_restriction_on_both_axes(bool swap)
    {
        var source = CreateSignedSource();
        if (swap)
            source = source.SwapUV();
        var domain = swap ? new Bounds2d(.125, .75, .875, 1) : new Bounds2d(.75, .125, 1, .875);
        var restriction = new HomogeneousSplineIntersectionRestriction(source, domain);
        double[] wanted = [.4375, .625, 1];
        for (var u = 0; u < restriction.Surface.ControlPointCountU; u++)
        for (var v = 0; v < restriction.Surface.ControlPointCountV; v++)
        {
            var control = restriction.Controls[u * restriction.Surface.ControlPointCountV + v];
            var weight = wanted[swap ? v : u];
            await Assert.That(control.Nominal.Weight).IsEqualTo(weight);
            await Assert.That(control.Bounds.Weight.Low).IsGreaterThan(0d);
            await Assert.That(control.Bounds.Weight.Low).IsLessThanOrEqualTo(weight);
            await Assert.That(control.Bounds.Weight.High).IsGreaterThanOrEqualTo(weight);
        }
        var chart = SurfaceIntersections.PrepareHomogeneousSplineIntersectionPatch(source, domain);
        await Assert.That(chart.Surface.ActiveSurfaceBounds).IsEqualTo(domain);
        var corner = chart.Pieces.Span[0].ControlProof!.ReadWorldControl(0);
        var point = source.Evaluate(domain.Min.X, domain.Min.Y);
        await Assert.That(corner.X.Low).IsLessThanOrEqualTo(point.X);
        await Assert.That(corner.X.High).IsGreaterThanOrEqualTo(point.X);
        await Assert.That(corner.Y.Low).IsLessThanOrEqualTo(.125);
        await Assert.That(corner.Y.High).IsGreaterThanOrEqualTo(.125);
    }

    [Test]
    public async Task Should_project_a_zero_weight_source_only_after_restriction_and_trace_the_actual_chart()
    {
        // The middle point is a finite homogeneous point at infinity. Cutting to the right quarter gives positive weights.
        HomogeneousPoint3d[] points = [new(new(0, 0, 0), 1), new(new(0, 1, 0), 1),
            new(new(-.25, 0, 0), 0), new(new(-.25, 0, 0), 0),
            new(new(1, 0, 0), 1), new(new(1, 1, 0), 1)];
        var source = new HomogeneousBSplineSurface(2, 1, points, [0, 0, 0, 1, 1, 1], [0, 0, 1, 1]);
        var domain = new Bounds2d(.75, 0, 1, 1);
        var patch = SurfaceIntersections.PrepareHomogeneousSplineIntersectionPatch(source, domain);
        await Assert.That(patch.Surface.Weights.SequenceEqual(new[] { .625, .625, .75, .75, 1d, 1d })).IsTrue();
        await Assert.That(() => SurfaceIntersections.PrepareHomogeneousSplineIntersectionPatch(source)).Throws<ArithmeticException>();

        var plane = SurfaceIntersections.PrepareAnalyticIntersectionPatch(new PlanarSurface3d(new(.9, 0, -1),
            new(0, 1, 0), new(0, 0, 2)), new(0, 0, 1, 1));
        await Assert.That(patch.Pieces.Span[0].ClassifyIntersectionWith(plane.Pieces.Span[0]))
            .IsNotEqualTo(SplineIntersectionCellRelation.Separated);
        const double tolerance = 1e-6;
        await Assert.That(SurfaceIntersections.TryIntersectSplineTraces(patch, plane, tolerance, out var intersection)).IsTrue();
        var result = intersection!;
        await Assert.That(result.Curves.Length).IsGreaterThan(0);
        foreach (var trace in result.Curves.ToArray())
        {
            var t = new ParameterInterval(trace.Curve.DomainStart, trace.Curve.DomainEnd);
            for (var i = 0; i <= 8; i++)
            {
                var parameter = t.Evaluate(i / 8d);
                var point = trace.Curve.Evaluate(parameter);
                var uv = trace.FirstParameters.Evaluate(parameter);
                await Assert.That(point.X).IsEqualTo(.9).Within(tolerance);
                await Assert.That(source.Evaluate(uv.X, uv.Y).OffsetFrom(point).Length).IsLessThanOrEqualTo(tolerance);
            }
        }
    }

    /// <summary>Ports the full-knot-break owning poles for the homogeneous preparation path.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_keep_exact_source_side_ownership_when_the_clipped_edge_is_a_full_break(bool swap)
    {
        var points = new HomogeneousPoint3d[8];
        double[] x = [1, 2, 7, 8];
        for (var u = 0; u < 4; u++)
        for (var v = 0; v < 2; v++)
            points[swap ? v * 4 + u : u * 2 + v] = new(new(x[u], v, 0), 1);
        double[] wide = [0, 0, .5, .5, 1, 1];
        double[] narrow = [0, 0, 1, 1];
        var source = new HomogeneousBSplineSurface(1, 1, points, swap ? narrow : wide, swap ? wide : narrow);
        var leftDomain = swap ? new Bounds2d(0, 0, 1, .5) : new Bounds2d(0, 0, .5, 1);
        var rightDomain = swap ? new Bounds2d(0, .5, 1, 1) : new Bounds2d(.5, 0, 1, 1);
        var left = SurfaceIntersections.PrepareHomogeneousSplineIntersectionPatch(source, leftDomain);
        var right = SurfaceIntersections.PrepareHomogeneousSplineIntersectionPatch(source, rightDomain);
        var uv = swap ? new Point2d(.25, .5) : new Point2d(.5, .25);
        await Assert.That(source.Evaluate(uv.X, uv.Y)).IsEqualTo(new Point3d(7, .25, 0));
        await Assert.That(left.EvaluateIntersectionSource(uv)).IsEqualTo(new Point3d(2, .25, 0));
        await Assert.That(right.EvaluateIntersectionSource(uv)).IsEqualTo(new Point3d(7, .25, 0));
        await Assert.That(left.Pieces.Span[0].ClassifyIntersectionWith(right.Pieces.Span[0]))
            .IsEqualTo(SplineIntersectionCellRelation.Separated);
        var full = SurfaceIntersections.PrepareHomogeneousSplineIntersectionPatch(source);
        await Assert.That(full.Pieces.Length).IsEqualTo(2);
        await Assert.That(full.Pieces.Span[0].Surface.Evaluate(uv.X, uv.Y)).IsEqualTo(new Point3d(2, .25, 0));
        await Assert.That(full.Pieces.Span[1].Surface.Evaluate(uv.X, uv.Y)).IsEqualTo(new Point3d(7, .25, 0));
    }

    private static HomogeneousBSplineSurface CreateSignedSource()
    {
        double[] weights = [1, -.5, 1];
        var points = new HomogeneousPoint3d[6];
        for (var u = 0; u < 3; u++)
        for (var v = 0; v < 2; v++)
        {
            var weight = weights[u];
            points[2 * u + v] = new(new(u * .5 * weight, v * weight, 0), weight);
        }
        return new(2, 1, points, [0, 0, 0, 1, 1, 1], [0, 0, 1, 1]);
    }
}
