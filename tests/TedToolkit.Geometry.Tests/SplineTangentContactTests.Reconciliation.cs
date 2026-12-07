namespace TedToolkit.Geometry.Tests;

internal sealed partial class SplineTangentContactTests
{
    [Test]
    [Arguments("retain-tangent", "parabola", true, 1d)]
    [Arguments("replace-tangent", "parabola", true, .4)]
    [Arguments("retain-crossing", "saddle", false, 1d)]
    [Arguments("replace-crossing", "saddle", false, .4)]
    [Arguments("retain-in-tangent-band", "shallow-saddle", false, 1d)]
    public async Task Should_match_the_pinned_keep_or_replace_decision_for_an_existing_section(string name, string kind,
        bool tangent, double extent)
    {
        var native = (await ReadObservations())[name];
        var first = Patch("plane", 0, 0, false);
        var second = Patch(kind, 0, 0, false);
        var band = name == "retain-in-tangent-band";
        var domain = band ? new Bounds2d(.497, 0, 1, 1) : Full;
        var old = ExistingLine(extent, tangent, band);
        var seed = new SurfaceIntersectionSample(default, new(.5, .5), new(.5, .5));

        var result = SurfaceIntersections.RefineSplineContactSections(first, domain, second, domain, [old], [seed]);

        await Assert.That(result.Curves.Length).IsEqualTo((int)native[0]);
        await Assert.That(result.Junctions.Length).IsEqualTo((int)native[1]);
        await Assert.That(result.Curves.ToArray().Count(section => ReferenceEquals(old, section))).IsEqualTo((int)native[2]);
        await CheckReconciledSections(first, second, result, native);
    }

    [Test]
    public async Task Should_queue_the_second_saddle_discovered_while_tracing_the_first()
    {
        var native = (await ReadObservations())["secondary-saddle"];
        var first = Patch("plane", 0, 0, false);
        var second = Patch("dual-saddle", 0, 0, false);
        var seed = new SurfaceIntersectionSample(new(-.5, 0, 0), new(.25, .5), new(.25, .5));

        var result = SurfaceIntersections.FindSplineContactSections(first, Full, second, Full, [seed]);

        await Assert.That(result.Curves.Length).IsEqualTo((int)native[0]);
        await Assert.That(result.Junctions.Length).IsEqualTo((int)native[1]);
        var junctions = result.Junctions.ToArray().OrderBy(junction => junction.Point.X).ToArray();
        await Assert.That(junctions[0].Point.OffsetFrom(new(-.5, 0, 0)).Length).IsLessThanOrEqualTo(1e-9);
        await Assert.That(junctions[1].Point.OffsetFrom(new(.4375, 0, 0)).Length).IsLessThanOrEqualTo(1e-9);
        await CheckReconciledSections(first, second, result, native);
    }

    private static SplineSurfaceIntersectionCurve ExistingLine(double extent, bool tangent, bool startsAtJunction)
    {
        var a = tangent ? new Point3d(0, -extent, 0) : new(startsAtJunction ? 0 : -extent, 0, 0);
        var b = tangent ? new Point3d(0, extent, 0) : new(extent, 0, 0);
        var curve = new BSplineCurve(1, [a, b], [10, 10, 20, 20]);
        var uv = new BSplineCurve(1, [new((a.X + 1) / 2, (a.Y + 1) / 2, 0), new((b.X + 1) / 2, (b.Y + 1) / 2, 0)],
            [10, 10, 20, 20]);
        return new(curve, uv, uv, 0, 0, tangent ? SplineSectionKind.Tangent : SplineSectionKind.Crossing);
    }

    private static async Task CheckReconciledSections(BSplineSurface first, BSplineSurface second, SplineSurfaceIntersection result,
        double[] native)
    {
        var unmatched = result.Curves.ToArray().ToList();
        for (var i = 3; i < native.Length; i += 7)
        {
            var a = new Point3d(native[i + 1], native[i + 2], native[i + 3]);
            var b = new Point3d(native[i + 4], native[i + 5], native[i + 6]);
            var curve = unmatched.MinBy(c => EndGap(c.Curve, a, b))!;
            unmatched.Remove(curve);
            await Assert.That(EndGap(curve.Curve, a, b)).IsLessThanOrEqualTo(2 * Tolerance);
            await Assert.That(curve.Kind).IsEqualTo(native[i] == 1 ? SplineSectionKind.Tangent : SplineSectionKind.Crossing);
            if (curve.Curve.DomainStart != 10)
                await AssertFittedLifts(first, second, Full, Full, curve, false);
        }

        static double EndGap(BSplineCurve curve, Point3d a, Point3d b)
        {
            var from = curve.Evaluate(curve.DomainStart);
            var to = curve.Evaluate(curve.DomainEnd);
            return Math.Min(from.OffsetFrom(a).Length + to.OffsetFrom(b).Length, from.OffsetFrom(b).Length + to.OffsetFrom(a).Length);
        }
    }
}
