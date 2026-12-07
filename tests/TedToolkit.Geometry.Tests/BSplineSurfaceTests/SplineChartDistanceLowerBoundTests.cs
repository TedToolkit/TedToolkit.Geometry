namespace TedToolkit.Geometry.Tests.BSplineSurfaceTests;

internal sealed class SplineChartDistanceLowerBoundTests
{
    [Test]
    [Arguments(-1)]
    [Arguments(1)]
    public async Task Should_certify_a_far_homogeneous_sheet_for_either_global_weight_sign(int sign)
    {
        const double origin = 1 << 24;
        const double gap = .125;
        Point3d[] points = [new(origin - 1, -origin - 1, origin), new(origin - 1, -origin + 1, origin),
            new(origin + 1, -origin - 1, origin), new(origin + 1, -origin + 1, origin)];
        double[] weights = [.5, .75, .625, .875];
        var controls = points.Select((point, index) => HomogeneousPoint3d.FromCartesian(point, sign * weights[index])).ToArray();
        var surface = new HomogeneousBSplineSurface(1, 1, controls, [0, 0, 1, 1], [0, 0, 1, 1]);
        var lower = surface.GetDistanceLowerBound(new(origin, -origin, origin + gap), new(0, 0, 1, 1), gap / 2);
        var native = (await ReadNative())["far-rational-sheet"][0];
        await Assert.That(lower).IsGreaterThanOrEqualTo(gap / 2).And.IsLessThanOrEqualTo(gap);
        await Assert.That(Math.Abs(native - lower)).IsLessThan(1e-6);
    }

    [Test]
    public async Task Should_prove_a_nonzero_mixed_weight_and_refuse_a_projective_pole()
    {
        var regular = Create(-.25);
        var singular = Create(-1);
        var window = new Bounds2d(0, 0, 1, 1);
        var point = new Point3d(1, .5, 2);
        var lower = regular.GetDistanceLowerBound(point, window, 1.999999);
        await Assert.That(lower).IsGreaterThanOrEqualTo(1.999999).And.IsLessThanOrEqualTo(2);
        await Assert.That(() => singular.GetDistanceLowerBound(point, window)).Throws<ArithmeticException>();

        static HomogeneousBSplineSurface Create(double middleWeight) => new(2, 1, [
            new(new(0, 0, 0), 1), new(new(0, 1, 0), 1),
            new(new(middleWeight, 0, 0), middleWeight), new(new(middleWeight, middleWeight, 0), middleWeight),
            new(new(2, 0, 0), 1), new(new(2, 1, 0), 1),
        ], [0, 0, 0, 1, 1, 1], [0, 0, 1, 1]);
    }

    [Test]
    public async Task Should_include_both_evaluated_sides_at_the_closed_corner_of_a_window()
    {
        // Only the upper-right parameter corner evaluates on the block above (10,10).
        var points = (from x in new[] { 0, 1, 10, 11 } from y in new[] { 0, 1, 10, 11 }
            select new HomogeneousPoint3d(new(x, y, 0), 1)).ToArray();
        double[] knots = [0, 0, .5, .5, 1, 1];
        var surface = new HomogeneousBSplineSurface(1, 1, points, knots, knots);
        var point = new Point3d(10, 10, 1);
        var lower = surface.GetDistanceLowerBound(point, new(0, 0, .5, .5), 1.1);
        await Assert.That(surface.Evaluate(.5, .5)).IsEqualTo(new Point3d(10, 10, 0));
        await Assert.That(lower).IsGreaterThanOrEqualTo(.999999).And.IsLessThanOrEqualTo(1);
    }

    [Test]
    public async Task Should_compare_both_sides_of_a_periodic_window_with_the_pinned_spline()
    {
        var surface = CreatePeriodicSheet();
        var point = new Point3d(3, .5, 1);
        var native = (await ReadNative())["wrapped-spline"];
        var exact = Math.Sqrt(5.84);
        var clipped = surface.GetDistanceLowerBound(point, new(.9, 0, 1.1, 1), native[1]);
        var wound = surface.GetDistanceLowerBound(point, new(-2, 0, 3, 1), .999999);
        await Assert.That(surface.IsPeriodicU).IsTrue();
        await Assert.That(surface.IsPeriodicV).IsFalse();
        await Assert.That(native[0]).IsGreaterThanOrEqualTo(native[1]).And.IsLessThanOrEqualTo(exact + 1e-14);
        await Assert.That(clipped).IsGreaterThanOrEqualTo(native[1]).And.IsLessThanOrEqualTo(exact + 1e-14);
        await Assert.That(wound).IsGreaterThanOrEqualTo(.999999).And.IsLessThanOrEqualTo(1);
        await Assert.That(Math.Abs(wound - native[2])).IsLessThan(1e-10);
    }

    [Test]
    public async Task Should_continue_the_open_axis_only_when_enabled()
    {
        var surface = CreatePeriodicSheet();
        var window = new Bounds2d(1, 2, 1, 3);
        var point = new Point3d(0, 2.5, 2);
        await Assert.That(() => surface.GetDistanceLowerBound(point, window)).Throws<ArgumentOutOfRangeException>();
        var continued = surface.WithBoundaryContinuation();
        var lower = continued.GetDistanceLowerBound(point, window, 1.999999);
        await Assert.That(continued.Evaluate(1, 2.5)).IsEqualTo(new Point3d(0, 2.5, 0));
        await Assert.That(lower).IsGreaterThanOrEqualTo(1.999999).And.IsLessThanOrEqualTo(2);
    }

    private static PeriodicSplineSurface3d CreatePeriodicSheet() => new(new BSplineSurface(1, 1,
        [new(0, 0, 0), new(0, 1, 0), new(4, 0, 0), new(4, 1, 0), new(0, 0, 0), new(0, 1, 0)],
        [0, 0, .5, 1, 1], [0, 0, 1, 1]));

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("surface_distance_bounds", "TEDTOOLKIT_SURFACE_DISTANCE_BOUNDS_SOLIDCORE_REFERENCE");
}
