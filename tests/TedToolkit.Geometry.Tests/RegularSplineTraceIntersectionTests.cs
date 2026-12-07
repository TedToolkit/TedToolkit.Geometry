namespace TedToolkit.Geometry.Tests;

internal sealed class RegularSplineTraceIntersectionTests
{
    private const double Tolerance = 1e-6;

    [Test]
    [Arguments("regular-graph")]
    [Arguments("regular-clipped")]
    [Arguments("regular-closed")]
    [Arguments("regular-rational-seam")]
    [Arguments("regular-empty")]
    public async Task Should_match_the_pinned_spline_sections_through_complete_tracing(string name)
    {
        var expected = (await SolidCoreReference.ReadObservations("spline_trace_join", "TEDTOOLKIT_SPLINE_TRACE_JOIN_SOLIDCORE_REFERENCE"))[name];
        var (a, b) = Input(name);
        var clipped = name == "regular-clipped";
        var seam = name == "regular-rational-seam";
        var first = SurfaceIntersections.PrepareSplineIntersectionPatch(a, clipped ? new(.2, .15, .9, .5) : null);
        var second = SurfaceIntersections.PrepareSplineIntersectionPatch(b, clipped ? new(-.8, -.8, .65, .8) : null);
        await Assert.That(SurfaceIntersections.TryIntersectSplineTraces(first, second, Tolerance, out var result)).IsTrue();
        var pieces = result!.Curves.ToArray();
        await Assert.That(pieces.Length).IsEqualTo((int)expected[0]);
        await Assert.That(result.Points.Length).IsEqualTo(0);
        for (var i = 0; i < pieces.Length; i++)
        {
            var piece = pieces[i];
            var range = new ParameterInterval(piece.Curve.DomainStart, piece.Curve.DomainEnd);
            await Assert.That(piece.IsTangent).IsFalse();
            await Assert.That(piece.MaximumSampledDeviation).IsLessThanOrEqualTo(Tolerance);
            await Assert.That(piece.Curve.Knots.SequenceEqual(piece.FirstParameters.Knots)).IsTrue();
            await Assert.That(piece.Curve.Knots.SequenceEqual(piece.SecondParameters.Knots)).IsTrue();

            for (var j = 0; j <= 96; j++)
            {
                var t = range.Evaluate(j / 96d);
                var (p, direction) = piece.Curve.EvaluateWithDerivative(t);
                var q = piece.FirstParameters.Evaluate(t);
                var r = piece.SecondParameters.Evaluate(t);
                var firstDomain = first.Surface.ActiveSurfaceBounds;
                var secondDomain = second.Surface.ActiveSurfaceBounds;
                await Assert.That(firstDomain.Contains(new(q.X, q.Y), 1e-12)).IsTrue();
                await Assert.That(secondDomain.Contains(new(r.X, r.Y), 1e-12)).IsTrue();
                var uv = firstDomain.Clamp(new(q.X, q.Y));
                var st = secondDomain.Clamp(new(r.X, r.Y));
                var (x, au, av) = a.EvaluateWithDerivatives(uv.X, uv.Y);
                var (y, bu, bv) = b.EvaluateWithDerivatives(st.X, st.Y);
                await Assert.That(p.OffsetFrom(x).Length).IsLessThanOrEqualTo(1.1 * Tolerance);
                await Assert.That(p.OffsetFrom(y).Length).IsLessThanOrEqualTo(1.1 * Tolerance);
                await Assert.That(direction.Dot(au.Cross(av).Cross(bu.Cross(bv)))).IsGreaterThan(0);
                if (name == "regular-closed")
                    await Assert.That(double.Hypot(p.X, p.Y)).IsEqualTo(.6).Within(2 * Tolerance);
            }
            if (name == "regular-closed")
            {
                var start = piece.Curve.EvaluateWithDerivative(range.Min);
                var end = piece.Curve.EvaluateWithDerivative(range.Max, SplineKnotSide.Left);
                await Assert.That(start.Point).IsEqualTo(end.Point);
                await Assert.That(start.Derivative.Subtract(end.Derivative).Length).IsLessThanOrEqualTo(1e-10);
            }
            if (seam)
            {
                await Assert.That(piece.Curve.Evaluate(range.Min).OffsetFrom(piece.Curve.Evaluate(range.Max)).Length)
                    .IsLessThanOrEqualTo(Tolerance);
                await Assert.That(piece.FirstParameters.Evaluate(range.Min).X).IsEqualTo(4).Within(Tolerance);
                await Assert.That(piece.FirstParameters.Evaluate(range.Max).X).IsEqualTo(0).Within(Tolerance);
            }
            for (var j = 0; j < 6; j++)
            {
                var col = 1 + (6 * i + j) * 7;
                var point = new Point3d(expected[col], expected[col + 1], expected[col + 2]);
                var hit = piece.Curve.DropPoint(point, new(), range).Solution;
                await Assert.That(hit.HasValue).IsTrue();
                await Assert.That(hit!.Value.Distance).IsLessThanOrEqualTo(3 * Tolerance);
                var uv = piece.FirstParameters.Evaluate(hit.Value.Parameters.Min);
                var st = piece.SecondParameters.Evaluate(hit.Value.Parameters.Min);
                var uError = Math.Abs(uv.X - expected[col + 3]);
                await Assert.That(seam ? Math.Min(uError, Math.Abs(4 - uError)) : uError).IsLessThanOrEqualTo(3 * Tolerance);
                await Assert.That(uv.Y).IsEqualTo(expected[col + 4]).Within(3 * Tolerance);
                await Assert.That(st.X).IsEqualTo(expected[col + 5]).Within(3 * Tolerance);
                await Assert.That(st.Y).IsEqualTo(expected[col + 6]).Within(3 * Tolerance);
            }
        }
    }

    [Test]
    public async Task Should_respect_cancellation()
    {
        var (a, _) = Input("regular-graph");
        var first = SurfaceIntersections.PrepareSplineIntersectionPatch(a);
        using var cancelled = new CancellationTokenSource();
        cancelled.Cancel();
        await Assert.That(() => SurfaceIntersections.TryIntersectSplineTraces(first, first, Tolerance, out _, cancelled.Token))
            .Throws<OperationCanceledException>();
    }

    private static (BSplineSurface First, BSplineSurface Second) Input(string name)
    {
        double[] wide = [-1, -1, -1, 1, 1, 1];
        if (name is "regular-graph" or "regular-clipped")
        {
            var parabola = new BSplineSurface(2, 1, [new(0, 0, 0), new(0, 0, 1), new(.5, 0, 0), new(.5, 0, 1), new(1, 1, 0), new(1, 1, 1)],
                [0, 0, 0, 1, 1, 1], [0, 0, 1, 1]);
            return (parabola, new(2, 2, Graph(.2, .1), wide, wide));
        }
        if (name == "regular-rational-seam")
        {
            Point2d[] ring = [new(1, 0), new(1, 1), new(0, 1), new(-1, 1), new(-1, 0), new(-1, -1), new(0, -1), new(1, -1), new(1, 0)];
            var cylinder = new BSplineSurface(2, 1, ring.SelectMany(p => new[] { new Point3d(p.X, p.Y, 0), new(p.X, p.Y, 1) }).ToArray(),
                [0, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 4], [0, 0, 1, 1],
                Enumerable.Range(0, 18).Select(i => i / 2 % 2 == 0 ? 1 : Math.Sqrt(.5)).ToArray());
            var flat = new BSplineSurface(1, 1, [new(-2, -2, .2), new(-2, 2, .2), new(2, -2, .2), new(2, 2, .2)],
                [-2, -2, 2, 2], [-2, -2, 2, 2]);
            return (cylinder, flat);
        }
        var z = name == "regular-closed" ? .36 : 3;
        var plane = new BSplineSurface(1, 1, [new(-1, -1, z), new(-1, 1, z), new(1, -1, z), new(1, 1, z)],
            [-1, -1, 1, 1], [-1, -1, 1, 1]);
        return (new(2, 2, Graph(0, 1), wide, wide), plane);

        static Point3d[] Graph(double z, double scale)
        {
            double[] square = [1, -1, 1];
            var points = new Point3d[9];
            for (var i = 0; i < 3; i++)
            for (var j = 0; j < 3; j++)
                points[3 * i + j] = new(i - 1, j - 1, z + scale * (square[i] + square[j]));
            return points;
        }
    }
}
