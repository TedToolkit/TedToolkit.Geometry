namespace TedToolkit.Geometry.Tests;

internal sealed class SplineTraceRunsTests
{
    private const double Tolerance = 1e-6;

    [Test]
    [Arguments("seam-between")]
    [Arguments("seam-at-sample")]
    [Arguments("knot")]
    [Arguments("closed-seam")]
    [Arguments("sharp-corner")]
    [Arguments("pole-between")]
    [Arguments("pole-steep")]
    [Arguments("pole-at-end")]
    [Arguments("pole-near-miss")]
    public async Task Should_fit_pinned_trace_pieces_with_bounded_uv_lifts(string name)
    {
        var observed = await SolidCoreReference.ReadObservations("spline_trace_runs", "TEDTOOLKIT_SPLINE_TRACE_RUNS_SOLIDCORE_REFERENCE");
        var expected = observed[name];
        var (a, b, nodes) = MakeInput(name);
        var first = SurfaceIntersections.PrepareSplineIntersectionPatch(a);
        var second = SurfaceIntersections.PrepareSplineIntersectionPatch(b);
        await Assert.That(SurfaceIntersections.TryFitSplineTracePieces(first, second, nodes, Tolerance,
            out var pieces, isClosed: name is "closed-seam" or "pole-near-miss")).IsTrue();
        await Assert.That(pieces.Length).IsEqualTo((int)expected[0]);
        for (var i = 0; i < pieces.Length; i++)
        {
            var piece = pieces[i];
            var offset = 1 + 16 * i;
            await Assert.That(piece.Curve.DomainEnd).IsEqualTo(expected[offset]).Within(.002);
            await Assert.That(piece.MaximumSampledDeviation).IsLessThanOrEqualTo(Tolerance);
            await CheckEnd(piece.Curve.DomainStart, offset + 2);
            await CheckEnd(piece.Curve.DomainEnd, offset + 9);
            for (var j = 0; j <= 96; j++)
            {
                var t = piece.Curve.DomainEnd * (j / 96d);
                var p = piece.Curve.Evaluate(t);
                var uv = piece.FirstParameters.Evaluate(t);
                var st = piece.SecondParameters.Evaluate(t);
                await Assert.That(a.ActiveSurfaceBounds.Contains(new(uv.X, uv.Y), 1e-12)).IsTrue();
                await Assert.That(b.ActiveSurfaceBounds.Contains(new(st.X, st.Y), 1e-12)).IsTrue();
                var uvA = a.ActiveSurfaceBounds.Clamp(new(uv.X, uv.Y));
                var uvB = b.ActiveSurfaceBounds.Clamp(new(st.X, st.Y));
                await Assert.That(p.OffsetFrom(a.Evaluate(uvA.X, uvA.Y)).Length).IsLessThanOrEqualTo(1.25 * Tolerance);
                await Assert.That(p.OffsetFrom(b.Evaluate(uvB.X, uvB.Y)).Length).IsLessThanOrEqualTo(1.25 * Tolerance);
            }

            async Task CheckEnd(double t, int column)
            {
                var p = piece.Curve.Evaluate(t);
                var uv = piece.FirstParameters.Evaluate(t);
                var st = piece.SecondParameters.Evaluate(t);
                await Assert.That(p.OffsetFrom(new(expected[column], expected[column + 1], expected[column + 2])).Length)
                    .IsLessThanOrEqualTo(Tolerance);
                await Assert.That(uv.X).IsEqualTo(expected[column + 3]).Within(Tolerance);
                await Assert.That(uv.Y).IsEqualTo(expected[column + 4]).Within(Tolerance);
                await Assert.That(st.X).IsEqualTo(expected[column + 5]).Within(Tolerance);
                await Assert.That(st.Y).IsEqualTo(expected[column + 6]).Within(Tolerance);
            }
        }

        if (name == "knot")
        {
            var piece = pieces[0];
            var count = piece.Curve.Knots.ToArray().Where(t => t > 0 && t < piece.Curve.DomainEnd).Distinct()
                .Count(t => Math.Abs(piece.FirstParameters.Evaluate(t).X - 1) <= 1e-12);
            await Assert.That(count).IsEqualTo(1);
        }
        if (name is "pole-between" or "pole-steep" or "sharp-corner" or "seam-between" or "seam-at-sample")
            await Assert.That(pieces[0].Curve.Evaluate(pieces[0].Curve.DomainEnd))
                .IsEqualTo(pieces[1].Curve.Evaluate(pieces[1].Curve.DomainStart));
    }

    [Test]
    public async Task Should_use_the_approach_parameters_when_an_explicit_pole_has_an_arbitrary_longitude()
    {
        var (a, b, nodes) = MakeInput("pole-between");
        var first = SurfaceIntersections.PrepareSplineIntersectionPatch(a);
        var second = SurfaceIntersections.PrepareSplineIntersectionPatch(b);
        SurfaceIntersectionSample[] atPole = [nodes[0], nodes[1], new(default, new(3.87, 0), default), nodes[2], nodes[3]];
        await Assert.That(SurfaceIntersections.TryFitSplineTracePieces(first, second, atPole, Tolerance, out var pieces)).IsTrue();
        await Assert.That(pieces.Length).IsEqualTo(2);
        var left = pieces[0].FirstParameters;
        await Assert.That(left.Evaluate(left.DomainEnd)).IsEqualTo(new Point3d(.5, 0, 0));
        await Assert.That(pieces[1].FirstParameters.Evaluate(0)).IsEqualTo(new Point3d(2.5, 0, 0));
    }

    [Test]
    public async Task Should_leave_the_output_empty_if_any_piece_cannot_fit()
    {
        var (a, b, nodes) = MakeInput("seam-between");
        var first = SurfaceIntersections.PrepareSplineIntersectionPatch(a);
        var second = SurfaceIntersections.PrepareSplineIntersectionPatch(b);
        nodes[^1] = nodes[^1] with { Point = new(1, 1, .2) };
        await Assert.That(SurfaceIntersections.TryFitSplineTracePieces(first, second, nodes, Tolerance, out var pieces)).IsFalse();
        await Assert.That(pieces.Length).IsEqualTo(0);
        using var cancelled = new CancellationTokenSource();
        cancelled.Cancel();
        await Assert.That(() => SurfaceIntersections.TryFitSplineTracePieces(first, second, nodes, Tolerance, out _,
            cancellationToken: cancelled.Token)).Throws<OperationCanceledException>();
    }

    private static (BSplineSurface First, BSplineSurface Second, SurfaceIntersectionSample[] Samples) MakeInput(string name)
    {
        var pole = name.StartsWith("pole-", StringComparison.Ordinal);
        var vertical = pole && name != "pole-near-miss";
        var d = Math.Sqrt(.5);
        var first = name == "sharp-corner"
            ? new BSplineSurface(1, 1, [new(0, 0, 0), new(0, 0, 1), new(1, 0, 0), new(1, 0, 1), new(1, 1, 0), new(1, 1, 1)],
                [0, 0, 1, 2, 2], [0, 0, 1, 1])
            : Curtain(pole, d, pole && name != "pole-steep" ? .1 : 1);
        var z = name == "pole-near-miss" ? .004 : .2;
        Point3d[] flat = vertical
            ? [new(-2 * d, -2 * d, -2), new(-2 * d, -2 * d, 2), new(2 * d, 2 * d, -2), new(2 * d, 2 * d, 2)]
            : [new(-2, -2, z), new(-2, 2, z), new(2, -2, z), new(2, 2, z)];
        var second = new BSplineSurface(1, 1, flat, [-2, -2, 2, 2], [-2, -2, 2, 2]);
        Point2d[] uv = name switch
        {
            "pole-between" or "pole-steep" => [new(.5, .08), new(.5, .04), new(2.5, .045), new(2.5, .09)],
            "pole-at-end" => [new(.5, 1e-7), new(.5, .04), new(.5, .08)],
            "pole-near-miss" => Stations("closed-seam").Select(u => new Point2d(u, .04)).ToArray(),
            _ => Stations(name).Select(u => new Point2d(u, .2)).ToArray(),
        };
        return (first, second, uv.Select(q =>
        {
            var p = first.Evaluate(q.X, q.Y);
            return new SurfaceIntersectionSample(p, q, vertical ? new((p.X + p.Y) * d, p.Z) : new(p.X, p.Y));
        }).ToArray());
    }

    private static IEnumerable<double> Stations(string name) => name switch
    {
        "seam-between" => [3.84, 3.93, .06, .14],
        "seam-at-sample" => [3.84, 3.93, 0, .08, .14],
        "knot" => [.85, .96, 1.04, 1.18],
        "closed-seam" => Enumerable.Range(0, 50).Select(i => (.35 + .08 * i) % 4),
        "sharp-corner" => [.8, .96, 1.04, 1.18],
        _ => throw new ArgumentException("Unknown spline trace case.", nameof(name)),
    };

    private static BSplineSurface Curtain(bool pole, double weight, double height)
    {
        Point2d[] ring = [new(1, 0), new(1, 1), new(0, 1), new(-1, 1), new(-1, 0), new(-1, -1), new(0, -1), new(1, -1), new(1, 0)];
        return new(2, 1, ring.SelectMany(p => new[] { pole ? default : new Point3d(p.X, p.Y, 0), new(p.X, p.Y, height) }).ToArray(),
            [0, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 4], [0, 0, 1, 1],
            Enumerable.Range(0, 18).Select(i => i / 2 % 2 == 0 ? 1d : weight).ToArray());
    }
}
