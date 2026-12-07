namespace TedToolkit.Geometry.Tests;

internal sealed partial class SplineTangentContactTests
{
    [Test]
    [Arguments("fitted-tangent-line", "parabola", 0d, .5, false)]
    [Arguments("fitted-clipped-line", "parabola", 0d, .5, true)]
    [Arguments("fitted-tangent-ring", "ring", 0d, .75, false)]
    [Arguments("fitted-saddle", "saddle", 0d, .5, false)]
    [Arguments("fitted-near-miss", "saddle", 1e-9, .5, false)]
    public async Task Should_match_the_pinned_seeded_tangent_pass_and_both_fitted_lifts(string name, string kind,
        double height, double u, bool clipped)
    {
        var native = (await ReadObservations())[name];
        var a = Patch("plane", 0, 0, false);
        var b = Patch(kind, 0, height, false);
        var firstDomain = clipped ? new Bounds2d(0, .1, 1, .8) : Full;
        var secondDomain = clipped ? new Bounds2d(0, .2, 1, .9) : Full;
        var seed = new SurfaceIntersectionSample(default, new(u, .5), new(u, .5));
        SurfaceIntersectionSample[] seeds = kind == "ring" ? [seed, seed, new(default, new(.5, .75), new(.5, .75))] : [seed, seed];

        var found = SurfaceIntersections.FindSplineContactSections(a, firstDomain, b, secondDomain, seeds);

        await Assert.That(found.Curves.Length).IsEqualTo((int)native[0]);
        await Assert.That(found.Junctions.Length).IsEqualTo((int)native[1]);
        var candidates = found.Curves.ToArray().ToList();
        for (var index = 2; index < native.Length; index += 65)
        {
            var tangent = native[index] == 1;
            var closed = native[index + 1] == 1;
            var from = new Point3d(native[index + 2], native[index + 3], native[index + 4]);
            var piece = candidates.MinBy(c => Drop(c, from)?.Distance ?? double.PositiveInfinity)!;
            candidates.Remove(piece);
            await Assert.That(piece.Kind).IsEqualTo(tangent ? SplineSectionKind.Tangent : SplineSectionKind.Crossing);
            await AssertFittedLifts(a, b, firstDomain, secondDomain, piece, closed);
            for (var j = index + 2; j < index + 65; j += 7)
            {
                var target = new Point3d(native[j], native[j + 1], native[j + 2]);
                var hit = Drop(piece, target);
                await Assert.That(hit.HasValue).IsTrue();
                await Assert.That(hit!.Value.Distance).IsLessThanOrEqualTo(3 * Tolerance);
                var firstUv = piece.FirstParameters.Evaluate(hit.Value.Parameters.Min);
                var secondUv = piece.SecondParameters.Evaluate(hit.Value.Parameters.Min);
                await Assert.That(new Point2d(firstUv.X, firstUv.Y).DistanceTo(new(native[j + 3], native[j + 4])))
                    .IsLessThanOrEqualTo(3 * Tolerance);
                await Assert.That(new Point2d(secondUv.X, secondUv.Y).DistanceTo(new(native[j + 5], native[j + 6])))
                    .IsLessThanOrEqualTo(3 * Tolerance);
            }
        }
    }

    [Test]
    public async Task Should_refine_coarse_closed_contact_witnesses_and_reject_an_inconsistent_pair()
    {
        var a = Patch("plane", 0, 0, false);
        var b = Patch("ring", 0, 0, false);
        Point2d[] positions = [new(.75, .5), new(.5, .75), new(.25, .5), new(.5, .25), new(.75, .5)];
        var nodes = Array.ConvertAll(positions, uv => new SplineTangentContact(new(default, uv, uv), 0));
        var trace = new SplineContactTrace(SplineContactTraceEnd.Closed, nodes, default);

        var success = SurfaceIntersections.TryFitSplineContactTrace(a, Full, b, Full, trace, SplineContactTraceMode.Tangent, out var fitted);

        await Assert.That(success).IsTrue();
        await Assert.That(fitted!.Curve.ControlPoints.Length).IsGreaterThan(2 * nodes.Length);
        await AssertFittedLifts(a, b, Full, Full, fitted, closed: true);
        for (var i = 0; i <= 16; i++)
        {
            var section = fitted.Curve;
            var p = section.Evaluate(double.Lerp(section.DomainStart, section.DomainEnd, i / 16d));
            await Assert.That(double.Hypot(p.X, p.Y)).IsEqualTo(.5).Within(2 * Tolerance);
        }

        nodes[2] = new(new(default, positions[2], new(.3, .5)), 0);
        await Assert.That(SurfaceIntersections.TryFitSplineContactTrace(a, Full, b, Full, trace,
            SplineContactTraceMode.Tangent, out _)).IsFalse();
    }

    private static CurvePointSolution? Drop(SplineSurfaceIntersectionCurve section, Point3d point) => section.Curve.DropPoint(point, new()).Solution;

    private static async Task AssertFittedLifts(BSplineSurface a, BSplineSurface b, Bounds2d firstDomain, Bounds2d secondDomain,
        SplineSurfaceIntersectionCurve piece, bool closed)
    {
        await Assert.That(piece.Curve.Degree).IsEqualTo(3);
        await Assert.That(piece.Curve.Knots.SequenceEqual(piece.FirstParameters.Knots)).IsTrue();
        await Assert.That(piece.Curve.Knots.SequenceEqual(piece.SecondParameters.Knots)).IsTrue();
        await Assert.That(piece.FirstLiftDeviationBound).IsLessThanOrEqualTo(Tolerance);
        await Assert.That(piece.SecondLiftDeviationBound).IsLessThanOrEqualTo(Tolerance);
        var range = new ParameterInterval(piece.Curve.DomainStart, piece.Curve.DomainEnd);
        if (closed)
        {
            await Assert.That(piece.Curve.Evaluate(range.Min)).IsEqualTo(piece.Curve.Evaluate(range.Max));
            await Assert.That(piece.FirstParameters.Evaluate(range.Min)).IsEqualTo(piece.FirstParameters.Evaluate(range.Max));
            await Assert.That(piece.SecondParameters.Evaluate(range.Min)).IsEqualTo(piece.SecondParameters.Evaluate(range.Max));
        }
        for (var i = 0; i <= 64; i++)
        {
            var t = range.Evaluate(i / 64d);
            var p = piece.Curve.Evaluate(t);
            var uv = piece.FirstParameters.Evaluate(t);
            var st = piece.SecondParameters.Evaluate(t);
            await Assert.That(firstDomain.Contains(new(uv.X, uv.Y))).IsTrue();
            await Assert.That(secondDomain.Contains(new(st.X, st.Y))).IsTrue();
            await Assert.That(a.Evaluate(uv.X, uv.Y).OffsetFrom(p).Length).IsLessThanOrEqualTo(piece.FirstLiftDeviationBound + 1e-13);
            await Assert.That(b.Evaluate(st.X, st.Y).OffsetFrom(p).Length).IsLessThanOrEqualTo(piece.SecondLiftDeviationBound + 1e-13);
        }
    }
}
