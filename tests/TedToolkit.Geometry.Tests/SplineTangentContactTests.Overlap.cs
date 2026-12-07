namespace TedToolkit.Geometry.Tests;

internal sealed partial class SplineTangentContactTests
{
    private static readonly Bounds2d CommonPart = new(0, 0, .5, 1);

    [Test]
    [Arguments("partial-coincidence-interior", false)]
    [Arguments("partial-coincidence-remote-tangent", true)]
    public async Task Should_match_the_pinned_tangent_sections_outside_a_known_common_region(string name, bool outsideSeed)
    {
        var native = (await ReadObservations())[name];
        var plane = Patch("plane", 0, 0, false);
        var graph = PartlyFlat([0, 0, 1d / 24, -.125, .25], [1, 1, 1]);
        var existing = new SplineSurfaceIntersection([], [], [new(CommonPart, CommonPart)], [], null);
        var interior = OverlapSample(.25, .5);
        var exterior = OverlapSample(.75, .5);
        SurfaceIntersectionSample[] seeds = outsideSeed ? [interior, exterior] : [interior];

        var result = SurfaceIntersections.RefineSplineIntersectionContacts(plane, Full, graph, Full, existing, seeds);

        await Assert.That(result.Curves.Length).IsEqualTo((int)native[0]);
        await Assert.That(result.Junctions.Length).IsEqualTo((int)native[1]);
        await Assert.That(result.Overlaps.ToArray()).IsEquivalentTo(existing.Overlaps.ToArray());
        await CheckReconciledSections(plane, graph, result, native);
    }

    [Test]
    public async Task Should_return_the_common_region_and_remote_tangent_from_global_intersection()
    {
        var plane = Patch("plane", 0, 0, false);
        var graph = PartlyFlat([0, 0, 1d / 24, -.125, .25], [1, 1, 1]);

        var result = SurfaceIntersections.IntersectSplines(plane, Full, graph, Full);

        await Assert.That(result.Overlaps.ToArray()).IsEquivalentTo(new SplineSurfaceOverlap[] { new(CommonPart, CommonPart) });
        await Assert.That(result.Junctions.Length).IsEqualTo(0);
        var sections = result.Curves.ToArray();
        await Assert.That(sections.Length).IsEqualTo(2);
        var tangent = sections.Single(section => section.Kind == SplineSectionKind.Tangent);
        var ends = new[] { tangent.Curve.Evaluate(tangent.Curve.DomainStart), tangent.Curve.Evaluate(tangent.Curve.DomainEnd) };
        await Assert.That(ends.Min(point => point.Y)).IsEqualTo(-1d).Within(Tolerance);
        await Assert.That(ends.Max(point => point.Y)).IsEqualTo(1d).Within(Tolerance);
        foreach (var point in ends)
            await Assert.That(point.X).IsEqualTo(.5).Within(Tolerance);
        await Assert.That(sections.Count(section => section.Kind == SplineSectionKind.CoincidentBoundary)).IsEqualTo(1);
    }

    [Test]
    public async Task Should_clip_a_tangent_section_at_the_common_region_and_keep_its_boundary()
    {
        var plane = Patch("plane", 0, 0, false);
        var graph = PartlyFlat([0, 0, 1d / 6, .5, 1], [1, -1, 1]);
        var boundary = ExistingLine(1, tangent: true, startsAtJunction: false) with { Kind = SplineSectionKind.CoincidentBoundary };
        var exterior = OverlapSample(.75, .5);
        var existing = new SplineSurfaceIntersection([boundary], [exterior], [new(CommonPart, CommonPart)], [], null);

        var result = SurfaceIntersections.RefineSplineIntersectionContacts(plane, Full, graph, Full, existing, [exterior]);

        await Assert.That(result.Curves.Length).IsEqualTo(2);
        await Assert.That(ReferenceEquals(boundary, result.Curves[0])).IsTrue();
        await Assert.That(result.Overlaps.ToArray()).IsEquivalentTo(existing.Overlaps.ToArray());
        await Assert.That(result.Points.Length).IsEqualTo(0);
        await Assert.That(result.Junctions.Length).IsEqualTo(0);
        var curve = result.Curves[1];
        await Assert.That(curve.Kind).IsEqualTo(SplineSectionKind.Tangent);
        await AssertCommonEndpoint(curve, new(1, 0, 0));
        await AssertFittedLifts(plane, graph, Full, Full, curve, false);
    }

    [Test]
    public async Task Should_clip_a_crossing_branch_at_the_common_region_without_losing_the_exterior_junction()
    {
        var plane = Patch("plane", 0, 0, false);
        var graph = PartlyFlat([0, 0, -1d / 12, 0, .5], [-1, 0, 1]);
        var existing = new SplineSurfaceIntersection([], [], [new(CommonPart, CommonPart)], [], null);
        var exterior = OverlapSample(.75, .5);

        var result = SurfaceIntersections.RefineSplineIntersectionContacts(plane, Full, graph, Full, existing, [exterior]);

        await Assert.That(result.Curves.Length).IsEqualTo(2);
        await Assert.That(result.Junctions.Length).IsEqualTo(1);
        await Assert.That(result.Junctions[0].Point.OffsetFrom(exterior.Point).Length).IsLessThanOrEqualTo(1e-12);
        await Assert.That(result.Overlaps.ToArray()).IsEquivalentTo(existing.Overlaps.ToArray());
        foreach (var curve in result.Curves.ToArray())
        {
            await Assert.That(curve.Kind).IsEqualTo(SplineSectionKind.Crossing);
            if (curve.Curve.Evaluate(curve.Curve.DomainStart).OffsetFrom(default).Length <= Tolerance ||
                curve.Curve.Evaluate(curve.Curve.DomainEnd).OffsetFrom(default).Length <= Tolerance)
                await AssertCommonEndpoint(curve, new(1, 0, 0));
            await AssertFittedLifts(plane, graph, Full, Full, curve, false);
        }
        await Assert.That(result.Curves.ToArray().Any(curve =>
            curve.Curve.Evaluate(curve.Curve.DomainStart).OffsetFrom(default).Length <= Tolerance ||
            curve.Curve.Evaluate(curve.Curve.DomainEnd).OffsetFrom(default).Length <= Tolerance)).IsTrue();
    }

    private static async Task AssertCommonEndpoint(SplineSurfaceIntersectionCurve section, Point3d far)
    {
        var curve = section.Curve;
        var startAtBoundary = curve.Evaluate(curve.DomainStart).OffsetFrom(default).Length <= Tolerance;
        var boundary = startAtBoundary ? curve.DomainStart : curve.DomainEnd;
        var exterior = startAtBoundary ? curve.DomainEnd : curve.DomainStart;
        await Assert.That(curve.Evaluate(boundary).OffsetFrom(default).Length).IsLessThanOrEqualTo(Tolerance);
        await Assert.That(curve.Evaluate(exterior).OffsetFrom(far).Length).IsLessThanOrEqualTo(Tolerance);
        foreach (var trim in new[] { section.FirstParameters, section.SecondParameters })
        {
            await Assert.That(trim.Evaluate(boundary).X).IsEqualTo(.5).Within(1e-13);
            for (var i = 1; i <= 10; i++)
                await Assert.That(trim.Evaluate(double.Lerp(boundary, exterior, i / 10d)).X).IsGreaterThan(.5);
        }
    }

    private static SurfaceIntersectionSample OverlapSample(double u, double v) => new(new(2 * u - 1, 2 * v - 1, 0), new(u, v), new(u, v));

    private static BSplineSurface PartlyFlat(ReadOnlySpan<double> height, ReadOnlySpan<double> latitude)
    {
        var points = new Point3d[27];
        for (var i = 0; i < 9; i++)
        for (var j = 0; j < 3; j++)
            points[3 * i + j] = new(i / 4d - 1, j - 1d, i <= 4 ? 0 : height[i - 4] * latitude[j]);
        return new(4, 2, points, [0, 0, 0, 0, 0, .5, .5, .5, .5, 1, 1, 1, 1, 1], [0, 0, 0, 1, 1, 1]);
    }
}
