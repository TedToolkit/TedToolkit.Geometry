namespace TedToolkit.Geometry.Tests;

internal sealed class AlgebraicSplinePairTests
{
    private const double Tolerance = 1e-7;
    private static readonly Bounds2d Square = new(-1, -1, 1, 1);
    private static readonly Bounds2d Unit = new(0, 0, 1, 1);

    [Test]
    [Arguments("algebraic-pair-loop")]
    [Arguments("algebraic-pair-clipped")]
    [Arguments("algebraic-pair-touch")]
    [Arguments("algebraic-pair-apart")]
    [Arguments("algebraic-pair-saddle")]
    [Arguments("algebraic-pair-identical-cubic")]
    [Arguments("algebraic-pair-coincident-cubic")]
    [Arguments("algebraic-pair-rational")]
    public async Task Should_match_pinned_intersections_when_neither_spline_has_an_analytic_label(string name)
    {
        var expected = (await SplineImplicitFieldTests.ReadObservations())[name];
        var (a, b) = Input(name);
        var first = SurfaceIntersections.PrepareSplineIntersectionPatch(a);
        var second = SurfaceIntersections.PrepareSplineIntersectionPatch(b);
        var coincident = name.EndsWith("-cubic", StringComparison.Ordinal);
        if (coincident)
        {
            await Assert.That(first.TryFitAlgebraicSupport(out _, maximumDegree: 2)).IsFalse();
            await Assert.That(second.TryFitAlgebraicSupport(out _, maximumDegree: 2)).IsFalse();
        }

        await Assert.That(SurfaceIntersections.TryIntersectSplineTraces(first, second, Tolerance, out var intersection)).IsTrue();
        var result = intersection!;
        var pieces = result.Curves.ToArray();
        if (coincident)
        {
            await Assert.That(pieces.Length).IsGreaterThan(0);
            await Assert.That(pieces.All(p => p.IsCoincidentBoundary)).IsTrue();
            foreach (var piece in pieces)
            {
                var tail = piece.Curve.Evaluate(piece.Curve.DomainEnd);
                await Assert.That(pieces.Min(p => p.Curve.Evaluate(p.Curve.DomainStart).OffsetFrom(tail).Length))
                    .IsLessThanOrEqualTo(4 * Tolerance);
            }
        }
        else
            await Assert.That(pieces.Length).IsEqualTo((int)expected[0]);
        await Assert.That(result.Points.Length).IsEqualTo((int)expected[1]);
        await Assert.That(result.Junctions.Length).IsEqualTo((int)expected[2]);

        foreach (var piece in pieces)
        {
            await Assert.That(piece.IsCoincidentBoundary).IsEqualTo(coincident);
            await Assert.That(piece.MaximumSampledDeviation).IsLessThanOrEqualTo(Tolerance);
            await Assert.That(piece.Curve.Knots.SequenceEqual(piece.FirstParameters.Knots)).IsTrue();
            await Assert.That(piece.Curve.Knots.SequenceEqual(piece.SecondParameters.Knots)).IsTrue();
            var range = new ParameterInterval(piece.Curve.DomainStart, piece.Curve.DomainEnd);
            for (var i = 0; i <= 24; i++)
            {
                var t = range.Evaluate(i / 24d);
                var p = piece.Curve.Evaluate(t);
                var uv = piece.FirstParameters.Evaluate(t);
                var st = piece.SecondParameters.Evaluate(t);
                await CheckLifts(a, b, new(p, new(uv.X, uv.Y), new(st.X, st.Y)));
                if (name is "algebraic-pair-loop" or "algebraic-pair-clipped")
                    await Assert.That(double.Hypot(p.X, p.Y)).IsEqualTo(.6).Within(2 * Tolerance);
            }
        }

        var column = 3;
        var nativeLength = 0d;
        for (var curve = 0; curve < (int)expected[0]; curve++)
        {
            var closed = expected[column++] == 1;
            nativeLength += expected[column++];
            if (closed && !coincident)
            {
                var section = pieces[curve].Curve;
                await Assert.That(section.Evaluate(section.DomainEnd).OffsetFrom(section.Evaluate(section.DomainStart)).Length)
                    .IsLessThanOrEqualTo(Tolerance);
            }
            for (var station = 0; station < 5; station++, column += 7)
            {
                var reference = ReadPoint(expected, column);
                var (hit, parameter, gap) = FindClosest(pieces, reference);
                await Assert.That(gap).IsLessThanOrEqualTo(4 * Tolerance);
                var uv = hit.FirstParameters.Evaluate(parameter);
                var st = hit.SecondParameters.Evaluate(parameter);
                await Assert.That(new Point2d(uv.X, uv.Y).OffsetFrom(new(expected[column + 3], expected[column + 4])).Length)
                    .IsLessThanOrEqualTo(name == "algebraic-pair-rational" ? 3e-5 : 6 * Tolerance);
                await Assert.That(new Point2d(st.X, st.Y).OffsetFrom(new(expected[column + 5], expected[column + 6])).Length)
                    .IsLessThanOrEqualTo(6 * Tolerance);
            }
        }
        if (pieces.Length > 0)
            await Assert.That(pieces.Sum(p => p.Curve.GetArcLength())).IsEqualTo(nativeLength).Within(.002 * nativeLength);

        foreach (var point in result.Points.ToArray())
        {
            await Assert.That(point.Point.OffsetFrom(ReadPoint(expected, column)).Length).IsLessThanOrEqualTo(4 * Tolerance);
            await CheckLifts(a, b, point);
            column += 7;
        }
        foreach (var junction in result.Junctions.ToArray())
        {
            await Assert.That(junction.Point.OffsetFrom(ReadPoint(expected, column)).Length).IsLessThanOrEqualTo(4 * Tolerance);
            await CheckLifts(a, b, junction);
            column += 3;
        }
        await Assert.That(column).IsEqualTo(expected.Length);
    }

    private static async Task CheckLifts(BSplineSurface first, BSplineSurface second, SurfaceIntersectionSample sample)
    {
        var a = first.ActiveSurfaceBounds;
        var b = second.ActiveSurfaceBounds;
        await Assert.That(a.Contains(sample.FirstParameters, 2e-12)).IsTrue();
        await Assert.That(b.Contains(sample.SecondParameters, 2e-12)).IsTrue();
        var uv = a.Clamp(sample.FirstParameters);
        var st = b.Clamp(sample.SecondParameters);
        await Assert.That(first.Evaluate(uv.X, uv.Y).OffsetFrom(sample.Point).Length).IsLessThanOrEqualTo(1.1 * Tolerance);
        await Assert.That(second.Evaluate(st.X, st.Y).OffsetFrom(sample.Point).Length).IsLessThanOrEqualTo(1.1 * Tolerance);
    }

    private static (FittedSplineIntersectionTrace Piece, double Parameter, double Gap) FindClosest(
        FittedSplineIntersectionTrace[] pieces, Point3d point)
    {
        FittedSplineIntersectionTrace? best = null;
        var parameter = 0d;
        var gap = double.PositiveInfinity;
        foreach (var candidate in pieces)
        {
            var range = new ParameterInterval(candidate.Curve.DomainStart, candidate.Curve.DomainEnd);
            var solve = candidate.Curve.DropPoint(point, new(), range).Solution;
            if (solve is { } found && found.Distance < gap)
                (best, parameter, gap) = (candidate, found.Parameters.Min, found.Distance);
        }
        return (best ?? throw new InvalidOperationException("No fitted station was found."), parameter, gap);
    }

    private static Point3d ReadPoint(double[] values, int start) => new(values[start], values[start + 1], values[start + 2]);

    private static (BSplineSurface First, BSplineSurface Second) Input(string name) => name switch
    {
        "algebraic-pair-loop" => (Graph(1, 1, 0, Square), Graph(.5, .5, .18, Square)),
        "algebraic-pair-clipped" => (Graph(.5, .5, .18, new(.18, -.85, .31, .85)), Graph(1, 1, 0, Square)),
        "algebraic-pair-touch" => (Graph(1, 1, 0, Square), Graph(.5, .5, 0, Square)),
        "algebraic-pair-apart" => (Graph(1, 1, 0, Square), Graph(.5, .5, -.0001, Square)),
        "algebraic-pair-saddle" => (Graph(1, 2, 0, Square), Graph(2, 1, 0, Square)),
        "algebraic-pair-identical-cubic" => (Graph(1, 1, 0, Unit, 3), Graph(1, 1, 0, Unit, 3)),
        "algebraic-pair-coincident-cubic" => (Graph(1, 1, 0, Unit, 3), Graph(1, 1, 0, new(.16, .21, .79, .83), 3)),
        "algebraic-pair-rational" => (Cylinder(), Graph(.38, .38, .1, new(-2, -2, 2, 2))),
        _ => throw new ArgumentOutOfRangeException(nameof(name)),
    };

    private static BSplineSurface Graph(double xScale, double yScale, double level, Bounds2d bounds, int degree = 2)
    {
        var points = new Point3d[(degree + 1) * (degree + 1)];
        for (var i = 0; i <= degree; i++)
        for (var j = 0; j <= degree; j++)
            points[i * (degree + 1) + j] = new(bounds.U.Evaluate((double)i / degree), bounds.V.Evaluate((double)j / degree),
                level + xScale * Power(bounds.U, i, degree) + yScale * Power(bounds.V, j, degree));
        return new(degree, degree, points, Knots(bounds.U, degree), Knots(bounds.V, degree));

        static double Power(ParameterInterval span, int at, int degree) => Math.Pow(span.Min, degree - at) * Math.Pow(span.Max, at);

        static double[] Knots(ParameterInterval span, int degree)
        {
            var knots = new double[2 * (degree + 1)];
            knots.AsSpan(0, degree + 1).Fill(span.Min);
            knots.AsSpan(degree + 1).Fill(span.Max);
            return knots;
        }
    }

    private static BSplineSurface Cylinder()
    {
        var w = Math.Sqrt(.5);
        return new(2, 1, [new(1, 0, 0), new(1, 0, 1), new(1, 1, 0), new(1, 1, 1), new(0, 1, 0), new(0, 1, 1)],
            [0, 0, 0, 90, 90, 90], [0, 0, 1, 1], [1, 1, w, w, 1, 1]);
    }
}
