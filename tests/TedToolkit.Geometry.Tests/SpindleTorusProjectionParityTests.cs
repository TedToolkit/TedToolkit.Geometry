namespace TedToolkit.Geometry.Tests;

internal sealed class SpindleTorusProjectionParityTests
{
    // SolidCore torus.rs::spindle_torus_nearest_point_reaches_the_tube_past_the_axis.
    [Test]
    [Arguments(1.3558, 2.4325, .3, 0d, 0d)]
    [Arguments(1.3558, 2.4325, .2, .3, .5)]
    [Arguments(1.3558, 2.4325, -.7, -.4, .1)]
    [Arguments(1.1456, 2.0119, .1, .05, .9)]
    [Arguments(1d, .5, 2d, .3, .2)]
    [Arguments(1d, .5, .2, -.1, .05)]
    public async Task Should_reach_the_nearest_meridian_circle(double major, double minor,
        double x, double y, double z)
    {
        var surface = new ToroidalSurface3d(Frame3d.Identity, major, minor);
        var target = new Point3d(x, y, z);
        var rho = double.Hypot(x, y);
        var near = Math.Abs(double.Hypot(rho - major, z) - minor);
        var far = Math.Abs(double.Hypot(rho + major, z) - minor);
        var expected = Math.Min(near, far);
        var projector = new SurfaceProjector(surface);
        await Assert.That(projector.TryProject(target, out var projection, expected + 1e-10)).IsTrue();
        await Assert.That(Math.Abs(projection.Distance - expected)).IsLessThan(1e-8);
        var projectedRadius = double.Hypot(projection.Point.X, projection.Point.Y);
        var onNear = Math.Abs(double.Hypot(projectedRadius - major, projection.Point.Z) - minor);
        var onFar = Math.Abs(double.Hypot(projectedRadius + major, projection.Point.Z) - minor);
        await Assert.That(Math.Min(onNear, onFar)).IsLessThan(1e-8);
        await Assert.That(surface.Evaluate(projection.Parameters.X, projection.Parameters.Y)).IsEqualTo(projection.Point);
        if (expected > 1e-8)
            await Assert.That(projector.TryProject(target, out _, expected - 1e-8)).IsFalse();

        if (major > minor)
        {
            var ring = new SurfaceProjector(new TorusSurface3d(Frame3d.Identity, major, minor));
            await Assert.That(ring.TryProject(target, out var existing)).IsTrue();
            await Assert.That(Math.Abs(existing.Distance - projection.Distance)).IsLessThan(1e-10);
        }
    }

    [Test]
    [Arguments(-1.3558, 2.4325)]
    [Arguments(-2d, .5)]
    [Arguments(1d, 1d)]
    [Arguments(0d, 1d)]
    public async Task Should_project_the_signed_or_horn_chart_and_preserve_periodic_copies(double major, double minor)
    {
        var surface = new ToroidalSurface3d(Frame3d.Identity, major, minor);
        var target = new Point3d(.3, -.25, .6);
        var rho = double.Hypot(target.X, target.Y);
        var expected = Math.Min(Math.Abs(double.Hypot(rho - major, target.Z) - minor),
            Math.Abs(double.Hypot(rho + major, target.Z) - minor));
        var projector = new SurfaceProjector(surface);
        await Assert.That(projector.TryProject(target, out var projection)).IsTrue();
        await Assert.That(Math.Abs(projection.Distance - expected)).IsLessThan(1e-10);
        var reference = new Point2d(projection.Parameters.X + Math.Tau, projection.Parameters.Y - Math.Tau);
        var lifted = projector.LiftParametersNear(projection.Parameters, reference);
        await Assert.That(lifted).IsEqualTo(reference);
        var point = surface.Evaluate(lifted.X, lifted.Y);
        var gap = double.Hypot(double.Hypot(point.X - projection.Point.X, point.Y - projection.Point.Y),
            point.Z - projection.Point.Z);
        await Assert.That(gap).IsLessThan(1e-10);
    }

    [Test]
    public async Task Should_use_the_hint_at_an_axial_target()
    {
        var surface = new ToroidalSurface3d(Frame3d.Identity, 1.3558, 2.4325);
        var projector = new SurfaceProjector(surface);
        var target = new Point3d(0, 0, .35);
        var hint = new Point2d(1.23, 0);
        await Assert.That(projector.TryProject(target, out var projection, hint: hint)).IsTrue();
        await Assert.That(projection.Parameters.X).IsEqualTo(hint.X);
        var expected = Math.Abs(double.Hypot(surface.MajorRadius, target.Z) - surface.MinorRadius);
        await Assert.That(Math.Abs(projection.Distance - expected)).IsLessThan(1e-10);
    }
}
