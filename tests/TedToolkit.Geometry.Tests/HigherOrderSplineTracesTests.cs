namespace TedToolkit.Geometry.Tests;

internal sealed class HigherOrderSplineTracesTests
{
    private const double Tolerance = 1e-6;
    private static readonly PlanarSurface3d Plane = new(default, new(1, 0, 0), new(0, 1, 0));

    [Test]
    [Arguments("tangent-cubic-line", 3, 0d, false, 0d)]
    [Arguments("tangent-cubic-skew", 3, .2, false, 0d)]
    [Arguments("tangent-quartic-skew", 4, .2, false, 0d)]
    [Arguments("tangent-quartic-transposed", 4, -.15, true, 0d)]
    [Arguments("tangent-quartic-apart", 4, .2, false, 1e-4)]
    [Arguments("tangent-quartic-split", 4, .2, false, -1e-4)]
    public async Task Should_match_pinned_tangent_transverse_and_disjoint_sections(
        string name, int order, double slope, bool transpose, double offset)
    {
        var expected = (await SplineImplicitFieldTests.ReadObservations())[name];
        var source = HeightSurface(order, slope, transpose, offset);
        var first = SurfaceIntersections.PrepareSplineIntersectionPatch(source);
        var second = SurfaceIntersections.PrepareAnalyticIntersectionPatch(Plane, new(.1, .15, .9, .85));
        if (offset == 0)
        {
            var cell = first.Pieces.Span[0];
            await Assert.That(cell.TryTraceImplicitCell(Plane, Tolerance, out var trace)).IsTrue();
            await Assert.That(trace!.Sections.Length).IsEqualTo(1);
            var section = trace.Sections.Span[0];
            await Assert.That(section.IsTangent).IsTrue();
            await Assert.That(section.SweepAxis).IsEqualTo(transpose ? SurfaceParameterAxis.U : SurfaceParameterAxis.V);
            for (var i = 0; i <= 16; i++)
            {
                var q = section.Evaluate(section.SweepInterval.Evaluate(i / 16d));
                await Assert.That(transpose ? q.Y - slope * q.X : q.X - slope * q.Y).IsEqualTo(.35).Within(2e-11);
            }
        }

        await Assert.That(SurfaceIntersections.TryIntersectSplineTraces(first, second, Tolerance, out var result)).IsTrue();
        await Assert.That(result!.Curves.Length).IsEqualTo((int)expected[0]);
        await Assert.That(result.Points.Length).IsEqualTo(0);
        await Assert.That(result.Junctions.Length).IsEqualTo(0);

        var pieces = result.Curves.ToArray();
        var unmatched = pieces.ToList();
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
                var target = new Point3d(expected[at], expected[at + 1], expected[at + 2]);
                var hit = piece.Curve.DropPoint(target, new(), range).Solution;
                await Assert.That(hit.HasValue).IsTrue();
                await Assert.That(hit!.Value.Distance).IsLessThanOrEqualTo(2 * Tolerance);
                var t = hit.Value.Parameters.Min;
                var a = piece.FirstParameters.Evaluate(t);
                var b = piece.SecondParameters.Evaluate(t);
                await Assert.That(new Point2d(a.X, a.Y).OffsetFrom(new(expected[at + 3], expected[at + 4])).Length)
                    .IsLessThanOrEqualTo(2 * Tolerance);
                await Assert.That(new Point2d(b.X, b.Y).OffsetFrom(new(expected[at + 5], expected[at + 6])).Length)
                    .IsLessThanOrEqualTo(2 * Tolerance);
            }
        }
    }

    private static BSplineSurface HeightSurface(int order, double slope, bool transpose, double offset)
    {
        const double contact = .35;
        var factor = new BernsteinSurfacePolynomial(1, 1, transpose
            ? [-contact, 1 - contact, -contact - slope, 1 - contact - slope]
            : [-contact, -contact - slope, 1 - contact, 1 - contact - slope]);
        var power = factor;
        for (var n = 1; n < order; n++)
            power = power.Multiply(factor);
        var points = new Point3d[(order + 1) * (order + 1)];
        for (var i = 0; i <= order; i++)
        for (var j = 0; j <= order; j++)
        {
            var index = i * (order + 1) + j;
            points[index] = new((double)i / order, (double)j / order, power.Coefficients[index] + offset);
        }
        var knots = new double[2 * (order + 1)];
        knots.AsSpan(order + 1).Fill(1);
        return new(order, order, points, knots, knots);
    }
}
