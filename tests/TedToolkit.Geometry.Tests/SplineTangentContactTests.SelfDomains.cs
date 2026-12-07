namespace TedToolkit.Geometry.Tests;

internal sealed partial class SplineTangentContactTests
{
    [Test]
    [Arguments("self-same-domain", 1d, 0d, true)]
    [Arguments("self-overlapping-domains", .625, .375, true)]
    [Arguments("self-touching-domains", .5, .5, true)]
    [Arguments("self-disjoint-domains", .25, .75, true)]
    [Arguments("self-distinct-supports", 1d, 0d, false)]
    public async Task Should_match_the_pinned_decision_to_skip_trivial_self_contact(string name, double leftEnd,
        double rightStart, bool sameSupport)
    {
        var native = (await ReadObservations())[name];
        var surface = DoubleChartContact();
        var other = sameSupport ? surface : DoubleChartContact();
        var left = new Bounds2d(0, 0, leftEnd, 1);
        var right = new Bounds2d(rightStart, 0, 1, 1);

        var trivial = SurfaceIntersections.HasTrivialSplineContact(surface, left, other, right);

        await Assert.That(trivial).IsEqualTo(native[0] == 1);
        if (trivial)
        {
            var u = double.Lerp(rightStart, leftEnd, .5);
            var uv = new Point2d(u, .5);
            var seed = new SurfaceIntersectionSample(surface.Evaluate(u, .5), uv, uv);
            var result = SurfaceIntersections.FindSplineContactSections(surface, left, other, right, [seed]);
            await Assert.That(result.Curves.Length).IsEqualTo(0);
            await Assert.That(result.Junctions.Length).IsEqualTo(0);
        }
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_keep_the_two_original_uv_charts_for_disjoint_self_contact(bool reverse)
    {
        var native = (await ReadObservations())["self-disjoint-tangent"];
        var surface = DoubleChartContact();
        var left = new Bounds2d(0, 0, .25, 1);
        var right = new Bounds2d(.75, 0, 1, 1);
        var (first, second) = reverse ? (right, left) : (left, right);
        var seed = new SurfaceIntersectionSample(default, first.Midpoint, second.Midpoint);
        var start = new Point3d(native[4], native[5], native[6]);
        var end = new Point3d(native[7], native[8], native[9]);

        var seeded = SurfaceIntersections.FindSplineContactSections(surface, first, surface, second, [seed]);
        var global = SurfaceIntersections.IntersectSplines(surface, first, surface, second);

        foreach (var result in new[] { seeded, global })
        {
            await Assert.That(result.Curves.Length).IsEqualTo((int)native[0]);
            await Assert.That(result.Junctions.Length).IsEqualTo((int)native[1]);
            await Assert.That(result.Overlaps.Length).IsEqualTo(0);
            var section = result.Curves[0];
            await Assert.That(section.Kind).IsEqualTo(SplineSectionKind.Tangent);
            var curve = section.Curve;
            var a = curve.Evaluate(curve.DomainStart);
            var b = curve.Evaluate(curve.DomainEnd);
            var gap = Math.Min(a.OffsetFrom(start).Length + b.OffsetFrom(end).Length, a.OffsetFrom(end).Length + b.OffsetFrom(start).Length);
            await Assert.That(gap).IsLessThanOrEqualTo(2 * Tolerance);
            for (var i = 0; i <= 8; i++)
            {
                var t = double.Lerp(curve.DomainStart, curve.DomainEnd, i / 8d);
                var point = curve.Evaluate(t);
                var uv = section.FirstParameters.Evaluate(t);
                var st = section.SecondParameters.Evaluate(t);
                await Assert.That(uv.X).IsEqualTo(first.U.Midpoint).Within(1e-10);
                await Assert.That(st.X).IsEqualTo(second.U.Midpoint).Within(1e-10);
                await Assert.That(surface.Evaluate(uv.X, uv.Y).OffsetFrom(point).Length).IsLessThanOrEqualTo(Tolerance);
                await Assert.That(surface.Evaluate(st.X, st.Y).OffsetFrom(point).Length).IsLessThanOrEqualTo(Tolerance);
            }
        }
    }

    private static BSplineSurface DoubleChartContact()
    {
        double[] x = [-1, 0, 1, 0, -1, 0, 1];
        double[] z = [0, 0, 0, 2, 1, -1, 1];
        var points = new Point3d[21];
        for (var i = 0; i < 7; i++)
        for (var j = 0; j < 3; j++)
            points[3 * i + j] = new(x[i], j - 1d, z[i]);
        return new(2, 2, points, [0, 0, 0, .25, .25, .75, .75, 1, 1, 1], [0, 0, 0, 1, 1, 1]);
    }
}
