namespace TedToolkit.Geometry.Tests;

internal sealed partial class SplineTangentContactTests
{
    [Test]
    [Arguments("self-retrace-sheared", false)]
    [Arguments("self-retrace-sheared-reversed", true)]
    public async Task Should_match_the_pinned_boundary_of_a_sheared_self_overlap(string name, bool reversed)
    {
        var native = (await ReadObservations())[name];
        var surface = ShearedRibbon();
        var first = reversed ? new Bounds2d(.75, .125, .96875, .75) : Full;
        var second = reversed ? new Bounds2d(.03125, .125, .25, .875) : Full;

        var hit = surface.IntersectSelf(firstDomain: first, secondDomain: second);

        await Assert.That(hit.Curves.Length).IsEqualTo((int)native[0]);
        await Assert.That(hit.Overlaps.Length + hit.Points.Length + hit.Junctions.Length).IsEqualTo(0);
        await Assert.That(hit.OverlapPolygons.Length).IsEqualTo(1);
        var vertices = hit.OverlapPolygons[0].Vertices.ToArray();
        await Assert.That(vertices.Length).IsEqualTo(3);
        await Assert.That(AreaInFirstChart(vertices)).IsGreaterThan(0);
        await Assert.That(AreaInXz(vertices)).IsEqualTo(reversed ? .28125 : 1.125).Within(1e-12);
        foreach (var section in hit.Curves.ToArray())
        {
            await Assert.That(section.Kind).IsEqualTo(SplineSectionKind.CoincidentBoundary);
            await CheckRetracedLifts(surface, section, first, second);
        }
        var curves = hit.Curves.ToArray();
        for (var row = 1; row < native.Length; row += 22)
            for (var sample = row + 1; sample < row + 22; sample += 7)
            {
                var p = new Point3d(native[sample], native[sample + 1], native[sample + 2]);
                var a = new Point2d(native[sample + 3], native[sample + 4]);
                var b = new Point2d(native[sample + 5], native[sample + 6]);
                await Assert.That(curves.Any(curve => CoversNativeWitness(curve, p, a, b))).IsTrue();
            }

        var uv = Centroid(vertices[0].FirstParameters, vertices[1].FirstParameters, vertices[2].FirstParameters);
        var st = Centroid(vertices[0].SecondParameters, vertices[1].SecondParameters, vertices[2].SecondParameters);
        await Assert.That(surface.Evaluate(uv.X, uv.Y).OffsetFrom(surface.Evaluate(st.X, st.Y)).Length).IsLessThanOrEqualTo(Tolerance);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_cover_a_sheared_self_overlap_once_after_inserting_knots(bool swapAxes)
    {
        var surface = ShearedRibbon().InsertKnotsU([.09375, .125, .84375, .90625]).InsertKnotsV([.25, .625]);
        if (swapAxes)
            surface = surface.SwapUV();

        var hit = surface.IntersectSelf();

        await Assert.That(hit.OverlapPolygons.Length).IsGreaterThan(1);
        await Assert.That(hit.Curves.Length).IsEqualTo(3);
        await Assert.That(hit.Overlaps.Length + hit.Points.Length + hit.Junctions.Length).IsEqualTo(0);
        var area = 0d;
        foreach (var polygon in hit.OverlapPolygons.ToArray())
            area += AreaInXz(polygon.Vertices);
        await Assert.That(area).IsEqualTo(1.125).Within(1e-12);
        var length = 0d;
        foreach (var section in hit.Curves.ToArray())
        {
            await Assert.That(section.Kind).IsEqualTo(SplineSectionKind.CoincidentBoundary);
            await CheckRetracedLifts(surface, section, Full, Full);
            var curve = section.Curve;
            length += curve.Evaluate(curve.DomainStart).OffsetFrom(curve.Evaluate(curve.DomainEnd)).Length;
            for (var i = 0; i <= 4; i++)
            {
                var p = curve.Evaluate(double.Lerp(curve.DomainStart, curve.DomainEnd, i / 4d));
                var gap = Math.Min(Math.Abs(p.X), Math.Min(Math.Abs(p.Z - 2), Math.Abs(p.Z - .5 - p.X)));
                await Assert.That(gap).IsLessThanOrEqualTo(Tolerance);
            }
        }
        await Assert.That(length).IsEqualTo(3 + 1.5 * Math.Sqrt(2)).Within(Tolerance);
    }

    [Test]
    public async Task Should_preserve_a_paired_overlap_polygon_during_contact_refinement()
    {
        var surface = ShearedRibbon();
        var hit = surface.IntersectSelf();

        var refined = SurfaceIntersections.RefineSplineIntersectionContacts(surface, Full, surface, Full, hit, []);

        await Assert.That(refined.OverlapPolygons.Length).IsEqualTo(1);
        await Assert.That(ReferenceEquals(refined.OverlapPolygons[0], hit.OverlapPolygons[0])).IsTrue();
        await Assert.That(refined.Curves.Length).IsEqualTo(hit.Curves.Length);
    }

    private static double AreaInXz(ReadOnlySpan<SurfaceIntersectionSample> vertices)
    {
        var origin = new Point2d(vertices[0].Point.X, vertices[0].Point.Z);
        var area = 0d;
        for (var i = 2; i < vertices.Length; i++)
        {
            var a = vertices[i - 1].Point;
            var b = vertices[i].Point;
            area += new Point2d(a.X, a.Z).OffsetFrom(origin).Cross(new Point2d(b.X, b.Z).OffsetFrom(origin));
        }
        return Math.Abs(area) / 2;
    }

    private static double AreaInFirstChart(SurfaceIntersectionSample[] vertices) =>
        vertices[1].FirstParameters.OffsetFrom(vertices[0].FirstParameters)
            .Cross(vertices[2].FirstParameters.OffsetFrom(vertices[0].FirstParameters)) / 2;

    private static Point2d Centroid(Point2d a, Point2d b, Point2d c) => new((a.X + b.X + c.X) / 3, (a.Y + b.Y + c.Y) / 3);

    private static BSplineSurface ShearedRibbon()
    {
        Point3d[] profile = [new(0, 0, 0), new(2, 0, 0), new(2, 1, .5), new(0, 1, .5), new(0, 0, .5), new(2, 0, 2.5)];
        var points = new Point3d[12];
        for (var i = 0; i < profile.Length; i++)
        {
            points[2 * i] = profile[i];
            points[2 * i + 1] = profile[i].Along(new(0, 0, 2), 1);
        }
        return new(1, 1, points, [0, 0, .25, .375, .5, .75, 1, 1], [0, 0, 1, 1]);
    }
}
