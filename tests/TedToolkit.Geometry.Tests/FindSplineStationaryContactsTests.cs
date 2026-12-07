namespace TedToolkit.Geometry.Tests;

internal sealed class FindSplineStationaryContactsTests
{
    private const double ModelTolerance = 1e-6;
    private const double CloseRoot = 2.5e-5;
    private static readonly Bounds2d UnitSquare = new(0, 0, 1, 1);

    /// <summary>Retains both nearby roots and merges repeated starts even with swapped inputs, an extra knot, or a close trim.</summary>
    [Test]
    [Arguments("close")]
    [Arguments("swapped")]
    [Arguments("distant-knot")]
    [Arguments("clipped")]
    public async Task Should_match_distinct_stationary_roots_inside_the_same_distance_band(string key)
    {
        var reference = await SolidCoreReference.ReadObservations("stationary_contacts", "TEDTOOLKIT_STATIONARY_CONTACTS_REFERENCE");
        var expected = reference[key];
        var graph = NearbyContacts();
        if (key == "distant-knot")
            graph = graph.InsertKnotU(.25, 4);
        var planeDomain = new Bounds2d(-3, -3, key == "clipped" ? CloseRoot + 4e-15 : 3, 3);
        var plane = Plane(planeDomain);
        var left = new SplineContactSeedPatches(new(.47, .43, .498, .57), new(-9e-5, -.001, -1e-7, .001));
        var right = new SplineContactSeedPatches(new(.502, .43, .53, .57),
            new(1e-7, -.001, Math.Min(9e-5, planeDomain.Max.X), .001));
        SplineTangentContact[] found;
        if (key == "swapped")
            found = SurfaceIntersections.FindSplineStationaryContacts(plane, planeDomain, graph, UnitSquare,
                [new(right.Second, right.First), new(left.Second, left.First), new(right.Second, right.First)], ModelTolerance);
        else
            found = SurfaceIntersections.FindSplineStationaryContacts(graph, UnitSquare, plane, planeDomain,
                [left, right, left, right], ModelTolerance);

        await Compare(found, expected);
        await Assert.That(found.Length).IsEqualTo(2);
        await Assert.That(found[0].Sample.Point.OffsetFrom(found[1].Sample.Point).Length).IsLessThan(100 * ModelTolerance);
        foreach (var contact in found)
        {
            var (g, p) = key == "swapped" ? (contact.Sample.SecondParameters, contact.Sample.FirstParameters)
                : (contact.Sample.FirstParameters, contact.Sample.SecondParameters);
            await Assert.That(UnitSquare.Contains(g) && planeDomain.Contains(p)).IsTrue();
            await Assert.That(graph.Evaluate(g.X, g.Y).OffsetFrom(plane.Evaluate(p.X, p.Y)).Length).IsLessThan(1e-12);
        }
    }

    /// <summary>Discovers a regular contact at the apex and rejects separated surfaces with a stationary normal pair.</summary>
    [Test]
    [Arguments("apex", 0d)]
    [Arguments("near-miss", 5e-7)]
    public async Task Should_require_a_contact_in_model_space(string key, double shift)
    {
        var reference = await SolidCoreReference.ReadObservations("stationary_contacts", "TEDTOOLKIT_STATIONARY_CONTACTS_REFERENCE");
        double[] coordinates = [-2, 0, 2];
        double[] heights = [4, -4, 4];
        var graph = new BSplineSurface(2, 2, [.. from i in Enumerable.Range(0, 3) from j in Enumerable.Range(0, 3)
            select new Point3d(coordinates[i], coordinates[j], heights[i] + heights[j] + shift)],
            [0, 0, 0, 1, 1, 1], [0, 0, 0, 1, 1, 1]);
        var planeDomain = new Bounds2d(-3, -3, 3, 3);
        var plane = Plane(planeDomain);
        var seed = new SplineContactSeedPatches(UnitSquare, planeDomain);
        var discovered = SurfaceIntersections.FindSplineStationaryContacts(graph, UnitSquare, plane, planeDomain, [seed, seed]);
        await Compare(discovered, reference[key]);
    }

    /// <summary>Checks regularity, patch validation, and cancellation before accepting a seeded contact.</summary>
    [Test]
    public async Task Should_decline_nonisolated_coplanar_seeds()
    {
        var plane = Plane(UnitSquare);
        var seeds = new[] { new SplineContactSeedPatches(UnitSquare, UnitSquare) };
        var found = SurfaceIntersections.FindSplineStationaryContacts(plane, UnitSquare, plane, UnitSquare, seeds);
        await Assert.That(found.Length).IsEqualTo(0);
        await Assert.That(() => SurfaceIntersections.FindSplineStationaryContacts(plane, UnitSquare, plane, UnitSquare, [default]))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => SurfaceIntersections.FindSplineStationaryContacts(plane, UnitSquare, plane, UnitSquare, seeds,
            cancellationToken: new(true))).Throws<OperationCanceledException>();
    }

    /// <summary>Tests a collapsed edge without regular seeds and retains the paired witness in either operand order.</summary>
    [Test]
    [Arguments("pole", false, 0d)]
    [Arguments("pole-swapped", true, 0d)]
    [Arguments("pole-near-miss", false, -5e-7)]
    public async Task Should_match_the_native_pole_contact(string key, bool swapped, double height)
    {
        var reference = await SolidCoreReference.ReadObservations("stationary_contacts", "TEDTOOLKIT_STATIONARY_CONTACTS_REFERENCE");
        var cap = Cap();
        var planeDomain = new Bounds2d(-3, -3, 3, 3);
        var plane = Plane(planeDomain, height);
        var found = swapped
            ? SurfaceIntersections.FindSplineStationaryContacts(plane, planeDomain, cap, UnitSquare, [])
            : SurfaceIntersections.FindSplineStationaryContacts(cap, UnitSquare, plane, planeDomain, []);

        await Compare(found, reference[key]);
        if (height != 0)
            return;
        var intersection = swapped ? SurfaceIntersections.IntersectSplines(plane, planeDomain, cap, UnitSquare)
            : SurfaceIntersections.IntersectSplines(cap, UnitSquare, plane, planeDomain);
        await Assert.That(intersection.Curves.Length).IsEqualTo(0);
        await Assert.That(intersection.Points.Length).IsEqualTo(1);
        await Assert.That(intersection.Points[0].Point.OffsetFrom(default).Length).IsLessThan(1e-12);
    }

    /// <summary>Uses the upper in-domain limit of a reversed pole and respects both chart clipping and the contact normal.</summary>
    [Test]
    public async Task Should_require_the_pole_inside_the_working_chart_with_a_parallel_normal()
    {
        var cap = Cap().ReverseV();
        var planeDomain = new Bounds2d(-3, -3, 3, 3);
        var plane = Plane(planeDomain);
        var found = SurfaceIntersections.FindSplineStationaryContacts(cap, UnitSquare, plane, planeDomain, []);
        await Assert.That(found.Single().Sample.FirstParameters).IsEqualTo(new Point2d(.5, 1));
        var trimmed = new Bounds2d(0, 0, 1, .9);
        await Assert.That(SurfaceIntersections.FindSplineStationaryContacts(cap, trimmed, plane, planeDomain, []).Length)
            .IsEqualTo(0);
        var tilted = new BSplineSurface(1, 1, [new(-3, -3, -3), new(-3, 3, -3), new(3, -3, 3), new(3, 3, 3)],
            [-3, -3, 3, 3], [-3, -3, 3, 3]);
        await Assert.That(SurfaceIntersections.FindSplineStationaryContacts(cap, UnitSquare, tilted, planeDomain, []).Length)
            .IsEqualTo(0);
    }

    /// <summary>Finds an isolated contact beside a crossing in the ordinary intersection entry point.</summary>
    [Test]
    public async Task Should_preserve_the_crossing_and_discover_the_separate_contact()
    {
        var reference = await SolidCoreReference.ReadObservations("stationary_contacts", "TEDTOOLKIT_STATIONARY_CONTACTS_REFERENCE");
        var graph = CrossingAndContact();
        var planeDomain = new Bounds2d(-3, -3, 3, 3);
        var plane = Plane(planeDomain);

        var intersection = SurfaceIntersections.IntersectSplines(graph, UnitSquare, plane, planeDomain, ModelTolerance);

        await Assert.That(intersection.Points.Length).IsEqualTo((int)reference["mixed"][0]);
        var sample = intersection.Points[0];
        var native = reference["mixed"];
        await Assert.That(sample.Point.OffsetFrom(new(native[1], native[2], native[3])).Length).IsLessThan(2e-10);
        await Assert.That(sample.FirstParameters.OffsetFrom(new(native[4], native[5])).Length).IsLessThan(2e-8);
        await Assert.That(sample.SecondParameters.OffsetFrom(new(native[6], native[7])).Length).IsLessThan(2e-10);
        var crossings = reference["mixed-crossings"];
        await Assert.That(intersection.Curves.Length).IsEqualTo((int)crossings[0]);
        var section = intersection.Curves[0];
        await Assert.That(section.Kind).IsEqualTo(SplineSectionKind.Crossing);
        var a = section.Curve.Evaluate(section.Curve.DomainStart);
        var b = section.Curve.Evaluate(section.Curve.DomainEnd);
        if (a.Y > b.Y)
            (a, b) = (b, a);
        await Assert.That(a.OffsetFrom(new(crossings[1], crossings[2], crossings[3])).Length).IsLessThan(2e-10);
        await Assert.That(b.OffsetFrom(new(crossings[4], crossings[5], crossings[6])).Length).IsLessThan(2e-10);
    }

    private static async Task Compare(SplineTangentContact[] found, double[] expected)
    {
        await Assert.That(found.Length).IsEqualTo((int)expected[0]);
        var ordered = found.OrderBy(contact => contact.Sample.Point.X).ToArray();
        for (var i = 0; i < ordered.Length; i++)
        {
            var start = 1 + i * 8;
            var (sample, gap) = ordered[i];
            await Assert.That(sample.Point.OffsetFrom(new(expected[start], expected[start + 1], expected[start + 2])).Length)
                .IsLessThan(2e-10);
            await Assert.That(sample.FirstParameters.OffsetFrom(new(expected[start + 3], expected[start + 4])).Length).IsLessThan(2e-9);
            await Assert.That(sample.SecondParameters.OffsetFrom(new(expected[start + 5], expected[start + 6])).Length).IsLessThan(2e-9);
            await Assert.That(gap).IsLessThan(1e-12);
        }
    }

    private static BSplineSurface Plane(Bounds2d domain, double height = 0) => new(1, 1,
        [new(domain.Min.X, domain.Min.Y, height), new(domain.Min.X, domain.Max.Y, height),
            new(domain.Max.X, domain.Min.Y, height), new(domain.Max.X, domain.Max.Y, height)],
        [domain.Min.X, domain.Min.X, domain.Max.X, domain.Max.X], [domain.Min.Y, domain.Min.Y, domain.Max.Y, domain.Max.Y]);

    private static BSplineSurface Cap() => new(1, 2, [default, new(.5, 0, 0), new(1, 0, 1), default, new(0, .5, 0), new(0, 1, 1)],
        [0, 0, 1, 1], [0, 0, 0, 1, 1, 1]);

    private static BSplineSurface CrossingAndContact()
    {
        const double contact = 5e-5;
        const double width = .001;
        double[] linear = [-1, -1d / 3, 1d / 3, 1];
        double[] square = [1, -1d / 3, -1d / 3, 1];
        double[] cube = [-1, 1, -1, 1];
        double[] knots = [0, 0, 0, 0, 1, 1, 1, 1];
        var controls = new Point3d[16];
        for (var i = 0; i < 4; i++)
        for (var j = 0; j < 4; j++)
        {
            var x = width * linear[i];
            var z = 1e8 * (width * width * width * cube[i] - 2 * contact * width * width * square[i] +
                contact * contact * x + x * width * width * square[j]);
            controls[i * 4 + j] = new(x, width * linear[j], z);
        }
        return new(3, 3, controls, knots, knots);
    }

    private static BSplineSurface NearbyContacts()
    {
        const double width = .001;
        const double height = .01;
        var a2 = CloseRoot * CloseRoot;
        var l2 = width * width;
        var endpoint = (l2 - a2) * (l2 - a2) / (4 * a2);
        var adjacent = endpoint - l2 * (l2 - a2) / (2 * a2);
        double[] zU = [endpoint, adjacent, endpoint + 2 * l2 / 3, adjacent, endpoint];
        double[] zV = [1, 0, -1d / 3, 0, 1];
        double[] knots = [0, 0, 0, 0, 0, 1, 1, 1, 1, 1];
        var points = from i in Enumerable.Range(0, 5) from j in Enumerable.Range(0, 5)
            select new Point3d(width * (i / 2d - 1), height * (j / 2d - 1), zU[i] + height * height * zV[j]);
        return new(4, 4, [.. points], knots, knots);
    }
}
