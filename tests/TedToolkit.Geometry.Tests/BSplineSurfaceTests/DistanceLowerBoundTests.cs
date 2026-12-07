namespace TedToolkit.Geometry.Tests.BSplineSurfaceTests;

internal sealed class DistanceLowerBoundTests
{
    /// <summary>Checks the full plane and the tighter bound from clipping its search domain.</summary>
    [Test]
    public async Task Should_certify_distance_to_a_clipped_plane()
    {
        var surface = Plane();
        var point = new Point3d(15, 9, 9);
        var domain = new Bounds2d(0, 0, .5, 1);
        var row = (await ReadNative())["clipped-plane"];
        var exact = Math.Sqrt(41);
        var whole = surface.GetDistanceLowerBound(point, 4);
        var half = surface.GetDistanceLowerBound(point, row[2], domain);
        await Assert.That(whole).IsGreaterThanOrEqualTo(4).And.IsLessThanOrEqualTo(5);
        await Assert.That(half).IsGreaterThanOrEqualTo(row[2]).And.IsLessThanOrEqualTo(exact);
        await Assert.That(Math.Abs(whole - row[0])).IsLessThanOrEqualTo(1e-12);
        await Assert.That(Math.Abs(half - row[1])).IsLessThanOrEqualTo(1e-12);
    }

    /// <summary>Checks outward rounding on a translated rational sheet with an exact vertical gap.</summary>
    [Test]
    public async Task Should_keep_a_rational_bound_below_the_exact_distance_far_from_the_origin()
    {
        const double origin = 1 << 24;
        const double gap = .125;
        var surface = new BSplineSurface(1, 1,
            [new(origin - 1, -origin - 1, origin), new(origin - 1, -origin + 1, origin),
                new(origin + 1, -origin - 1, origin), new(origin + 1, -origin + 1, origin)],
            [0, 0, 1, 1], [0, 0, 1, 1], [.5, .75, .625, .875]);
        var point = new Point3d(origin, -origin, origin + gap);
        var lower = surface.GetDistanceLowerBound(point, gap / 2);
        var native = (await ReadNative())["far-rational-sheet"][0];
        await Assert.That(lower).IsGreaterThanOrEqualTo(gap / 2).And.IsLessThanOrEqualTo(gap);
        await Assert.That(native).IsGreaterThanOrEqualTo(gap / 2).And.IsLessThanOrEqualTo(gap);
        await Assert.That(Math.Abs(lower - native)).IsLessThanOrEqualTo(1e-6);
    }

    /// <summary>Replays the two-span spline and verifies the refined bound against independently evaluated points.</summary>
    [Test]
    public async Task Should_refine_the_smallest_bound_across_original_knot_spans()
    {
        (double X, double Z)[] rows = [(0, 0), (1, 2), (3, -1), (4, .5)];
        var controls = rows.SelectMany(row => new Point3d[] { new(row.X, 0, row.Z), new(row.X, 2, row.Z + .3) }).ToArray();
        var surface = new BSplineSurface(2, 1, controls, [0, 0, 0, .5, 1, 1, 1], [0, 0, 1, 1]);
        var point = new Point3d(2, 1, 4);
        var row = (await ReadNative())["multi-span"];
        var sampled = double.PositiveInfinity;
        for (var i = 0; i <= 400; i++)
        for (var j = 0; j <= 40; j++)
            sampled = Math.Min(sampled, surface.Evaluate(i / 400d, j / 40d).OffsetFrom(point).Length);
        await Assert.That(Math.Abs(sampled - row[3])).IsLessThanOrEqualTo(1e-12);
        var lower = surface.GetDistanceLowerBound(point, row[2]);
        await Assert.That(surface.GetDistanceLowerBound(point)).IsLessThan(lower);
        await Assert.That(row[0]).IsLessThan(row[1]);
        await Assert.That(lower).IsGreaterThanOrEqualTo(row[2]).And.IsLessThanOrEqualTo(sampled);
        await Assert.That(row[1]).IsGreaterThanOrEqualTo(row[2]).And.IsLessThanOrEqualTo(sampled + 1e-12);
    }

    /// <summary>Verifies that subdividing a continuum of nearest points stays conservative when the cap is reached.</summary>
    [Test]
    public async Task Should_return_a_conservative_bound_when_the_patch_limit_is_reached()
    {
        var surface = new BSplineSurface(2, 1,
            [new(3, 0, 0), new(3, 0, 10), new(3, 3, 0), new(3, 3, 10), new(0, 3, 0), new(0, 3, 10)],
            [0, 0, 0, 1, 1, 1], [0, 0, 1, 1], [1, 1, Math.Sqrt(.5), Math.Sqrt(.5), 1, 1]);
        var point = new Point3d(0, 0, 5);
        var row = (await ReadNative())["cylinder-cap"];
        var initial = surface.GetDistanceLowerBound(point);
        var lower = surface.GetDistanceLowerBound(point, row[2]);
        await Assert.That(lower).IsGreaterThan(initial).And.IsLessThan(row[2]);
        await Assert.That(row[1]).IsGreaterThan(row[0]).And.IsLessThan(row[2]);
        await Assert.That(lower).IsGreaterThan(2.99);
        await Assert.That(row[1]).IsGreaterThan(2.99);
    }

    /// <summary>Checks the bound for a single parameter pair and the refusal of invalid input.</summary>
    [Test]
    public async Task Should_accept_a_point_domain_and_reject_invalid_queries()
    {
        var surface = Plane();
        var point = new Point3d(15, 9, 9);
        var corner = new Bounds2d(0, 0, 0, 0);
        var distance = Math.Sqrt(187);
        var lower = surface.GetDistanceLowerBound(point, domain: corner);
        await Assert.That(lower).IsGreaterThan(distance - 1e-12).And.IsLessThanOrEqualTo(distance);

        Action nonfinitePoint = () => surface.GetDistanceLowerBound(new(double.NaN, 0, 0));
        Action negativeTarget = () => surface.GetDistanceLowerBound(point, -1);
        Action outside = () => surface.GetDistanceLowerBound(point, domain: new(0, 0, 2, 1));
        await Assert.That(nonfinitePoint).Throws<ArgumentException>();
        await Assert.That(negativeTarget).Throws<ArgumentOutOfRangeException>();
        await Assert.That(outside).Throws<ArgumentOutOfRangeException>();
    }

    /// <summary>Replays the analytic plane bound when large authored parameters cancel the placement.</summary>
    [Test]
    public async Task Should_bound_a_far_affine_definition_in_its_original_coordinates()
    {
        const double far = 134_217_728;
        var plane = new PlanarSurface3d(new(-far, -far, 3), new(1, 0, 0), new(0, 1, 0));
        var window = new Bounds2d(far - 2, far - 2, far + 2, far + 2);
        var row = (await ReadNative())["far-affine-plane"];
        var lower = plane.GetDistanceLowerBound(new(0, 0, 8), window, row[1]);
        await Assert.That(lower).IsGreaterThanOrEqualTo(row[1]).And.IsLessThanOrEqualTo(5);
        await Assert.That(row[0]).IsGreaterThan(4.9999).And.IsLessThan(row[1]);
        await Assert.That(lower).IsGreaterThan(row[0]);
    }

    /// <summary>Retains the selected line or point on an affine plane with skew axes.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_keep_collapsed_parameter_windows_on_a_skew_plane(bool point)
    {
        var plane = new PlanarSurface3d(new(1, 2, 3), new(2, 0, 0), new(1, 1, 0));
        var window = point ? new Bounds2d(1, 0, 1, 0) : new Bounds2d(1, 1, 1, 3);
        var query = point ? new Point3d(6, 6, 3) : new Point3d(6, 5, 7);
        var exact = point ? 5 : 4;
        var lower = plane.GetDistanceLowerBound(query, window, exact - 1e-10);
        await Assert.That(lower).IsGreaterThanOrEqualTo(exact - 1e-10).And.IsLessThanOrEqualTo(exact);
        Action unbounded = () => plane.GetDistanceLowerBound(query, Bounds2d.Unbounded);
        await Assert.That(unbounded).Throws<ArgumentOutOfRangeException>();
    }

    /// <summary>Replays the procedural blend allowance and checks its effect on an independently placed definition.</summary>
    [Test]
    public async Task Should_subtract_the_certified_deviation_of_a_surface_form()
    {
        var form = new BSplineSurface(1, 1, [new(0, 0, 0), new(0, 1, 0), new(1, 0, 0), new(1, 1, 0)],
            [0, 0, 1, 1], [0, 0, 1, 1]);
        var row = (await ReadNative())["definition-slack"];
        var point = new Point3d(.5, .5, 1);
        var allowance = row[1];
        var lower = form.GetDefinitionDistanceLowerBound(point, .99, null, allowance);
        var exact = point.OffsetFrom(new(.5, .5, allowance)).Length;
        await Assert.That(lower).IsGreaterThanOrEqualTo(exact - 1e-10).And.IsLessThanOrEqualTo(exact);
        await Assert.That(Math.Abs(lower - row[0])).IsLessThanOrEqualTo(1e-9);
        await Assert.That(form.GetDefinitionDistanceLowerBound(point, 0, null, 2)).IsEqualTo(0);
    }

    private static BSplineSurface Plane() =>
        new(1, 1, [new(10, 0, 0), new(10, 0, 10), new(10, 10, 0), new(10, 10, 10)], [0, 0, 1, 1], [0, 0, 1, 1]);

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("surface_distance_bounds", "TEDTOOLKIT_SURFACE_DISTANCE_BOUNDS_SOLIDCORE_REFERENCE");
}
