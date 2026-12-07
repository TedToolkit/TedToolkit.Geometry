namespace TedToolkit.Geometry.Tests;

internal sealed class DomeSurfaceTests
{
    private static readonly Vector3d Axis = new(0, 0, 1);

    [Test]
    public async Task Should_retain_a_star_shaped_spline_edge_and_collapse_the_elliptical_patch_at_the_apex()
    {
        var edge = new BSplineCurve(2, [new(-1, -1, 0), new(0, -1.5, 0), new(1, -1, 0)],
            [1, 1, 1, 5, 5, 5], [1, 1.25, 1]);
        var created = DomeSurfaces.TryCreateEllipticalPatch(edge, default, Axis, 3, out var surface);
        await Assert.That(created).IsTrue();
        await Assert.That(surface!.DomainU).IsEqualTo((edge.DomainStart, edge.DomainEnd));
        var middle = Math.Sqrt(.5);
        foreach (var parameter in new[] { 1d, 2.9, 4d, 5d })
        {
            var profile = edge.Evaluate(parameter);
            await Assert.That(surface.Evaluate(parameter, 0).OffsetFrom(profile).Length).IsLessThan(1e-12);
            await Assert.That(surface.Evaluate(parameter, 1).OffsetFrom(new(0, 0, 3)).Length).IsLessThan(1e-12);
            var expected = new Point3d(profile.X * middle, profile.Y * middle, 3 * middle);
            await Assert.That(surface.Evaluate(parameter, .5).OffsetFrom(expected).Length).IsLessThan(1e-12);
        }
        await Assert.That(DomeSurfaces.TryCreateEllipticalPatch(edge.Reverse(), default, Axis, 3, out _)).IsTrue();
    }

    [Test]
    [Arguments(.5)]
    [Arguments(2)]
    [Arguments(4)]
    public async Task Should_construct_the_spherical_rim_apex_and_meridian_at_shallow_and_deep_heights(double height)
    {
        const double rimRadius = 2;
        var rim = new CircularArc3d(new Circle3d(default, rimRadius), .16, 1.4);
        var built = DomeSurfaces.TryCreateSphericalPatch(rim, height, out var surface);
        await Assert.That(built).IsTrue();
        var u = surface!.ActiveSurfaceBounds.U;
        var sphereRadius = (rimRadius * rimRadius + height * height) / (2 * height);
        var center = new Point3d(0, 0, height - sphereRadius);
        foreach (var position in new[] { 0d, .3, .7, 1d })
        {
            var t = u.Evaluate(position);
            var point = surface.Evaluate(t, 0);
            await Assert.That(point.OffsetFrom(default).Length).IsEqualTo(rimRadius).Within(1e-12);
            await Assert.That(surface.Evaluate(t, 1).OffsetFrom(new(0, 0, height)).Length).IsLessThan(1e-12);
            foreach (var meridian in new[] { .1, .4, .9 })
                await Assert.That(surface.Evaluate(t, meridian).OffsetFrom(center).Length).IsEqualTo(sphereRadius).Within(1e-12);
        }
    }

    [Test]
    public async Task Should_refuse_an_outline_that_loses_its_turn_or_leaves_the_plane()
    {
        var fold = new BSplineCurve(2, [new(-1, -1, 0), new(2, -1, 0), new(0, -1, 0)], [0, 0, 0, 1, 1, 1]);
        var radial = new BSplineCurve(1, [new(1, 0, 0), new(2, 0, 0)], [0, 0, 1, 1]);
        var tilted = new BSplineCurve(1, [new(-1, -1, 0), new(1, -1, .1)], [0, 0, 1, 1]);
        await Assert.That(DomeSurfaces.TryCreateEllipticalPatch(fold, default, Axis, 1, out _)).IsFalse();
        await Assert.That(DomeSurfaces.TryCreateEllipticalPatch(radial, default, Axis, 1, out _)).IsFalse();
        await Assert.That(DomeSurfaces.TryCreateEllipticalPatch(tilted, default, Axis, 1, out _)).IsFalse();
        await Assert.That(DomeSurfaces.TryCreateSphericalPatch(default, 1, out _)).IsFalse();
    }
}
