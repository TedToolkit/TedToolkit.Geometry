namespace TedToolkit.Geometry.Tests.SurfaceIntersectionCurve3dTests;

internal sealed class PlanePlaneIntersectionTests
{
    private const double Tolerance = 1e-6;
    private static readonly Bounds2d Unit = new(0, 0, 1, 1);
    private static readonly Bounds2d Centered = new(-1, -1, 1, 1);
    private static readonly PlanarSurface3d XY = new(default, new(1, 0, 0), new(0, 1, 0));

    [Test]
    [Arguments("orthogonal", PlanePlaneIntersectionKind.Segment)]
    [Arguments("oblique", PlanePlaneIntersectionKind.Segment)]
    [Arguments("outside-window", PlanePlaneIntersectionKind.None)]
    [Arguments("endpoint", PlanePlaneIntersectionKind.Point)]
    [Arguments("parallel", PlanePlaneIntersectionKind.None)]
    [Arguments("coincident-overlap", PlanePlaneIntersectionKind.Region)]
    [Arguments("coincident-disjoint", PlanePlaneIntersectionKind.None)]
    [Arguments("coincident-edge", PlanePlaneIntersectionKind.Segment)]
    [Arguments("coincident-corner", PlanePlaneIntersectionKind.Point)]
    public async Task Should_match_the_bounded_native_geometry(string fixture, PlanePlaneIntersectionKind kind)
    {
        var (firstDomain, second, secondDomain) = NativeCase(fixture);
        var hit = SurfaceIntersections.IntersectPlanes(XY, firstDomain, second, secondDomain);
        await Assert.That(hit.Kind).IsEqualTo(kind);
        await Assert.That(hit.SupportingPlanesCoincident).IsEqualTo(fixture.StartsWith("coincident", StringComparison.Ordinal));
        await CheckLifts(hit, XY, firstDomain, second, secondDomain);
        var native = await SolidCoreReference.ReadObservations("surface_sections", "TEDTOOLKIT_SURFACE_SECTIONS_SOLIDCORE_REFERENCE");
        var key = $"plane-plane-{fixture}";
        var count = native[key];
        var witnesses = 0;
        for (var i = 0; i < count[0] + count[1]; i++)
        {
            var values = native[$"{key}-{i}"];
            for (var j = 1; j < values.Length; j += 3)
            {
                var point = ReadPoint(values, j);
                if (values[0] == 2 && !WithinBothCoincidentUnitRectangles(point, second))
                    continue;
                await Close(DistanceToBoundary(hit, point), 0, 2e-9);
                witnesses++;
            }
        }
        if (fixture == "endpoint")
        {
            await Assert.That(count[0] + count[1]).IsEqualTo(0);
            var point = hit.Vertices.ToArray().Single();
            await Close(point.Point.OffsetFrom(ReadPoint(native["plane-plane-endpoint-witness"], 0)).Length, 0, 1e-12);
        }
        else if (kind != PlanePlaneIntersectionKind.None)
            await Assert.That(witnesses).IsGreaterThan(0);
        if (fixture == "coincident-overlap")
            await Close(Area(hit), .375, 1e-12);
        if (fixture == "coincident-edge")
        {
            await Assert.That(count[1]).IsEqualTo(4);
            await Close(hit.Segment!.Value.End.OffsetFrom(hit.Segment.Value.Start).Length, 1, 1e-12);
        }
        if (fixture == "coincident-corner")
        {
            await Assert.That(count[1]).IsEqualTo(5);
            await Assert.That(hit.Vertices.ToArray().Single().Point).IsEqualTo(new Point3d(1, 1, 0));
        }
    }

    [Test]
    public async Task Should_return_an_octagon_in_each_input_orientation()
    {
        var d = Math.Sqrt(.5);
        var outer = new PlanarSurface3d(default, new(d, d, 0), new(-d, d, 0));
        var first = SurfaceIntersections.IntersectPlanes(XY, Centered, outer, Centered);
        var reversed = SurfaceIntersections.IntersectPlanes(outer, Centered, XY, Centered);
        await Assert.That(first.Vertices.Length).IsEqualTo(8);
        await Assert.That(reversed.Vertices.Length).IsEqualTo(8);
        await Assert.That(first.Kind).IsEqualTo(PlanePlaneIntersectionKind.Region);
        await Assert.That(reversed.Kind).IsEqualTo(PlanePlaneIntersectionKind.Region);
        await Close(Area(first), 8 * (Math.Sqrt(2) - 1), 1e-12);
        await Close(Area(reversed), Area(first), 1e-12);
        foreach (var vertex in first.Vertices.ToArray())
            await Close(DistanceToBoundary(reversed, vertex.Point), 0, 1e-12);
        await CheckLifts(first, XY, Centered, outer, Centered);
        await CheckLifts(reversed, outer, Centered, XY, Centered);
    }

    [Test]
    public async Task Should_clip_in_two_skew_charts_at_a_translated_origin()
    {
        const double x = 100_000_000;
        const double y = -200_000_000;
        const double z = 300_000_000;
        var a = new PlanarSurface3d(new(x + 1, y - 2, z), new(2, 0, 0), new(.5, 1, 0));
        var b = new PlanarSurface3d(new(x + 1.5, y - 1, z + .25), new(0, 3, 0), new(0, -.5, 2));
        var ad = new Bounds2d(-1, -1, 1, 2);
        var bd = new Bounds2d(-.5, -.5, .125, .5);
        var hit = SurfaceIntersections.IntersectPlanes(a, ad, b, bd);
        await Assert.That(hit.Kind).IsEqualTo(PlanePlaneIntersectionKind.Segment);
        var segment = hit.Segment!.Value;
        await Close(segment.Start.OffsetFrom(new(x + 1.5, y - 2.4375, z)).Length, 0, 1e-7);
        await Close(segment.End.OffsetFrom(new(x + 1.5, y - .5625, z)).Length, 0, 1e-7);
        await CheckLifts(hit, a, ad, b, bd);
    }

    [Test]
    public async Task Should_keep_the_crossing_of_nearly_parallel_planes_outside_coincidence_tolerance()
    {
        var b = new PlanarSurface3d(default, new(1, 0, 1e-10), new(0, 1, 0));
        var domain = new Bounds2d(-1e5, -1, 1e5, 1);
        var hit = SurfaceIntersections.IntersectPlanes(XY, domain, b, domain);
        await Assert.That(hit.SupportingPlanesCoincident).IsFalse();
        await Assert.That(hit.Kind).IsEqualTo(PlanePlaneIntersectionKind.Segment);
        var line = hit.Segment!.Value;
        await Assert.That(line.Start).IsEqualTo(new Point3d(0, 1, 0));
        await Assert.That(line.End).IsEqualTo(new Point3d(0, -1, 0));
        await CheckLifts(hit, XY, domain, b, domain);
    }

    [Test]
    public async Task Should_enclose_both_lifts_when_small_angular_and_positional_gaps_are_coincident()
    {
        var b = new PlanarSurface3d(new(0, 0, 2e-7), new(1, 0, 1e-9), new(0, 1, 0));
        var hit = SurfaceIntersections.IntersectPlanes(XY, Centered, b, Centered);
        await Assert.That(hit.SupportingPlanesCoincident).IsTrue();
        await Assert.That(hit.Kind).IsEqualTo(PlanePlaneIntersectionKind.Region);
        await Assert.That(hit.LiftDeviationBound).IsGreaterThanOrEqualTo(2.01e-7);
        await Close(Area(hit), 4, 1e-12);
        await CheckLifts(hit, XY, Centered, b, Centered);
    }

    [Test]
    [Arguments(-1e-10, PlanePlaneIntersectionKind.Region)]
    [Arguments(1e-10, PlanePlaneIntersectionKind.None)]
    public async Task Should_distinguish_a_thin_overlap_from_a_real_gap(double gap, PlanePlaneIntersectionKind kind)
    {
        var b = new PlanarSurface3d(new(1 + gap, 0, 0), new(1, 0, 0), new(0, 1, 0));
        var hit = SurfaceIntersections.IntersectPlanes(XY, Unit, b, Unit);
        await Assert.That(hit.SupportingPlanesCoincident).IsTrue();
        await Assert.That(hit.Kind).IsEqualTo(kind);
        if (kind == PlanePlaneIntersectionKind.Region)
        {
            await Assert.That(hit.Vertices.Length).IsEqualTo(4);
            await Close(Area(hit), -gap, 1e-15);
        }
        await CheckLifts(hit, XY, Unit, b, Unit);
    }

    private static (Bounds2d First, PlanarSurface3d Second, Bounds2d SecondDomain) NativeCase(string fixture)
    {
        var first = new Bounds2d(-2, -2, 2, 2);
        var second = new Bounds2d(-.75, -.5, 1.25, .5);
        return fixture switch
        {
            "orthogonal" => (first, Vertical(new(1, 0, 0)), second),
            "oblique" => (first, new(new(.25, 0, .25), new Vector3d(1, 1, 0).Divide(Math.Sqrt(2)),
                new Vector3d(-.25, .25, 1).Divide(Math.Sqrt(1.125))), new(-1.5, -1, 1.5, 1)),
            "outside-window" => (first, Vertical(new(1, 4, 0)), second),
            "endpoint" => (new(-1, 0, 1, 1), Vertical(new(.5, 0, 0)), new(1, -1, 2, 1)),
            "parallel" => (first, Moved(new(0, 0, .01)), first),
            "coincident-overlap" => (Unit, new(new(.75, .5, 0), new(1, 0, 0), new(0, -1, 0)), new(-.5, -1, 1, 0)),
            "coincident-disjoint" => (first, Moved(new(10, 0, 0)), first),
            "coincident-edge" => (Unit, Moved(new(1, 0, 0)), Unit),
            _ => (Unit, Moved(new(1, 1, 0)), Unit),
        };

        static PlanarSurface3d Vertical(Point3d origin) => new(origin, new(0, 1, 0), new(0, 0, 1));
        static PlanarSurface3d Moved(Point3d origin) => new(origin, new(1, 0, 0), new(0, 1, 0));
    }

    private static bool WithinBothCoincidentUnitRectangles(Point3d point, PlanarSurface3d second) =>
        Unit.Clamp(new(point.X, point.Y)) == new Point2d(point.X, point.Y) &&
        Unit.Clamp(new(point.X - second.Origin.X, point.Y - second.Origin.Y)) ==
        new Point2d(point.X - second.Origin.X, point.Y - second.Origin.Y);

    private static async Task CheckLifts(PlanePlaneIntersection hit, PlanarSurface3d first, Bounds2d a,
        PlanarSurface3d second, Bounds2d b)
    {
        await Assert.That(hit.LiftDeviationBound).IsLessThanOrEqualTo(Tolerance);
        var vertices = hit.Vertices.ToArray();
        foreach (var item in vertices)
        {
            await Assert.That(a.Clamp(item.FirstParameters)).IsEqualTo(item.FirstParameters);
            await Assert.That(b.Clamp(item.SecondParameters)).IsEqualTo(item.SecondParameters);
            await Check(item);
        }
        for (var i = 0; vertices.Length >= 2 && i < vertices.Length; i++)
        {
            var left = vertices[i];
            var right = vertices[(i + 1) % vertices.Length];
            var p = left.Point.Midpoint(right.Point);
            await Check(new(p, Middle(left.FirstParameters, right.FirstParameters),
                Middle(left.SecondParameters, right.SecondParameters)));
        }

        async Task Check(SurfaceIntersectionSample item)
        {
            var firstPoint = first.Evaluate(item.FirstParameters.X, item.FirstParameters.Y);
            var secondPoint = second.Evaluate(item.SecondParameters.X, item.SecondParameters.Y);
            var roundoff = Math.Max(1e-13, 8 * (double.BitIncrement(1d) - 1) * item.Point.MaximumMagnitude);
            await Close(firstPoint.OffsetFrom(item.Point).Length, 0, hit.LiftDeviationBound + roundoff);
            await Close(secondPoint.OffsetFrom(item.Point).Length, 0, hit.LiftDeviationBound + roundoff);
        }

        static Point2d Middle(Point2d a, Point2d b) => new((a.X + b.X) / 2, (a.Y + b.Y) / 2);
    }

    private static double DistanceToBoundary(PlanePlaneIntersection result, Point3d point)
    {
        var vertices = result.Vertices;
        if (vertices.Length == 1)
            return point.OffsetFrom(vertices[0].Point).Length;
        var distance = double.PositiveInfinity;
        for (var i = 0; i < vertices.Length; i++)
        {
            var a = vertices[i].Point;
            var b = vertices[(i + 1) % vertices.Length].Point;
            var chord = b.OffsetFrom(a);
            var t = Math.Clamp(point.OffsetFrom(a).Dot(chord) / chord.Dot(chord), 0, 1);
            distance = Math.Min(distance, point.OffsetFrom(a.Along(chord, t)).Length);
        }
        return distance;
    }

    private static double Area(PlanePlaneIntersection result) =>
        PlanarGeometry.SignedPolygonArea(Array.ConvertAll(result.Vertices.ToArray(), vertex => vertex.Point), new(0, 0, 1));

    private static Point3d ReadPoint(double[] values, int index) => new(values[index], values[index + 1], values[index + 2]);

    private static async Task Close(double actual, double expected, double tolerance) =>
        await Assert.That(Math.Abs(actual - expected)).IsLessThanOrEqualTo(tolerance);
}
