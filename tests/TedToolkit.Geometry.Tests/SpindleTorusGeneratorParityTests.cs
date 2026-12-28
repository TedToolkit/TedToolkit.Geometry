namespace TedToolkit.Geometry.Tests;

internal sealed class SpindleTorusGeneratorParityTests
{
    // surface/surf_of_revolution/p3.rs::far_side_drop. With s = v - 1/2 the
    // signed radius and height are (-3 + 20s², 6s) / (3/2 - 2s²).
    // Thus |radius| <= 2, with radius -2 only at the stationary waist.
    [Test]
    [Arguments(9d / 4, 0d, .5, .25)]
    [Arguments(14d / 11, -12d / 11, .25, 0d)]
    [Arguments(14d / 11, 12d / 11, .75, 0d)]
    public async Task Should_use_the_weighted_station_on_the_opposite_meridian(
        double radius, double height, double station, double distance)
    {
        var profile = new BSplineCurve(2, [new(2, 0, -3), new(-4, 0, 0), new(2, 0, 3)],
            [0, 0, 0, 1, 1, 1], [1, 2, 1]);
        var surface = new SurfaceOfRevolution3d(Frame3d.Identity, profile);
        var target = new Point3d(0, -radius, height);
        var bounds = new Bounds2d(90, .125, 270, .875);
        var nearest = surface.SolveStepPoint(target, new(SurfacePointQuery.Closest, 1e-10, SingleResult: true), bounds).Single();
        await Assert.That(nearest.Parameters.Min.X).IsEqualTo(90d).Within(1e-8);
        await Assert.That(nearest.Parameters.Min.Y).IsEqualTo(station).Within(1e-8);
        await Assert.That(nearest.Distance).IsEqualTo(distance).Within(1e-9);
        await Assert.That(nearest.Point.OffsetFrom(new(0, distance - radius, height)).Length).IsLessThan(1e-8);

        var hits = surface.SolveStepPoint(target, new(SurfacePointQuery.Intersect, 1e-9), bounds);
        await Assert.That(hits.Length).IsEqualTo(distance == 0 ? 1 : 0);
    }

    [Test]
    public async Task Should_merge_both_sides_of_the_axis_in_step_order_including_the_mirrored_seam()
    {
        // Signed radius = 4v - 2 and height = (2v - 1)². The same point
        // is reached directly at v = 3/4 and past the axis at v = 1/4.
        var profile = new BSplineCurve(2, [new(-2, 0, 1), new(0, 0, -1), new(2, 0, 1)],
            [0, 0, 0, 1, 1, 1]);
        var surface = new SurfaceOfRevolution3d(Frame3d.Identity, profile);
        var target = new Point3d(-1, 0, .25);
        var contacts = surface.SolveStepPoint(target, new(SurfacePointQuery.Intersect, 1e-9));
        await Assert.That(contacts.Length).IsEqualTo(3);
        for (var i = 0; i < contacts.Length; i++)
        {
            var uv = contacts[i].Parameters.Min;
            await Assert.That(uv.X).IsEqualTo(180d * i).Within(1e-9);
            await Assert.That(uv.Y).IsEqualTo(i == 1 ? .75 : .25).Within(1e-9);
            await Assert.That(contacts[i].Point.OffsetFrom(target).Length).IsLessThan(1e-9);
        }

        var trimmed = surface.SolveStepPoint(target, new(SurfacePointQuery.Intersect, 1e-9), new(180, .125, 360, .5));
        var last = trimmed.Single().Parameters.Min;
        await Assert.That(last.X).IsEqualTo(360d).Within(1e-9);
        await Assert.That(last.Y).IsEqualTo(.25).Within(1e-9);
    }

    [Test]
    public async Task Should_take_all_negative_contacts_on_a_self_crossing_cubic_profile()
    {
        // q = 2v - 1. The profile (3q² - 2, 0, 3q(q² - 1/4)) has two
        // distinct preimages for the reflected point (-5/4, 0, 0).
        var profile = new BSplineCurve(3,
            [new(1, 0, -2.25), new(-3, 0, 3.25), new(-3, 0, -3.25), new(1, 0, 2.25)],
            [0, 0, 0, 0, 1, 1, 1, 1]);
        var surface = new SurfaceOfRevolution3d(Frame3d.Identity, profile);
        var target = new Point3d(0, 1.25, 0);
        var contacts = surface.SolveStepPoint(target, new(SurfacePointQuery.Intersect, 1e-9));
        await Assert.That(contacts.Length).IsEqualTo(2);
        for (var i = 0; i < contacts.Length; i++)
        {
            await Assert.That(contacts[i].Parameters.Min.X).IsEqualTo(270d).Within(1e-9);
            await Assert.That(contacts[i].Parameters.Min.Y).IsEqualTo(.25 + .5 * i).Within(1e-9);
            await Assert.That(contacts[i].Distance).IsLessThan(1e-9);
        }
    }

    [Test]
    public async Task Should_retain_the_rectangular_search_for_an_unclamped_profile()
    {
        // Uniform quadratic knots give r = -5/2 + 6(v - 1/2)² and z = 3(v - 1/2).
        var profile = BSplineCurve.CreateUnclamped(2, [new(2, 0, -3), new(-4, 0, 0), new(2, 0, 3)],
            [-2, -1, 0, 1, 2, 3]);
        var surface = new SurfaceOfRevolution3d(Frame3d.Identity, profile);
        var target = new Point3d(2.75, 0, 0);
        var nearest = surface.SolveStepPoint(target, new(SurfacePointQuery.Closest, 1e-10, SingleResult: true)).Single();
        await Assert.That(nearest.Distance).IsEqualTo(.25).Within(1e-9);
        await Assert.That(nearest.Point.OffsetFrom(new(2.5, 0, 0)).Length).IsLessThan(1e-7);
        await Assert.That(nearest.Parameters.Min.X).IsEqualTo(180d).Within(1e-6);
        await Assert.That(nearest.Parameters.Min.Y).IsEqualTo(.5).Within(1e-8);
    }

    [Test]
    public async Task Should_require_a_negative_witness_even_when_the_control_hull_crosses_the_axis()
    {
        // Radius = 1/2 + 4(v - 1/2)². Only the middle pole has negative X.
        var profile = new BSplineCurve(2, [new(1.5, 0, -1), new(-.5, 0, 0), new(1.5, 0, 1)],
            [0, 0, 0, 1, 1, 1]);
        var surface = new SurfaceOfRevolution3d(Frame3d.Identity, profile);
        var target = new Point3d(0, .25, 0);
        var nearest = surface.SolveStepPoint(target, new(SurfacePointQuery.Closest, 1e-10, SingleResult: true)).Single();
        await Assert.That(nearest.Distance).IsEqualTo(.25).Within(1e-9);
        await Assert.That(nearest.Point.OffsetFrom(new(0, .5, 0)).Length).IsLessThan(1e-7);
        await Assert.That(nearest.Parameters.Min.X).IsEqualTo(90d).Within(1e-6);
        await Assert.That(nearest.Parameters.Min.Y).IsEqualTo(.5).Within(1e-8);
    }
}
