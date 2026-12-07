namespace TedToolkit.Geometry.Tests.BSplineSurfaceTests;

internal sealed class SeededPointDropTests
{
    private static readonly Bounds2d Trim = new(.25, .125, .875, .75);

    /// <summary>Matches the native local witnesses for interior, boundary, normal, and contact searches.</summary>
    [Test]
    [Arguments("interior", .7, .2, 2d, .1, .9, SurfacePointDropMode.Closest, false, false)]
    [Arguments("trimmed-edge", -.2, .6, .5, .7, .2, SurfacePointDropMode.Closest, true, false)]
    [Arguments("trimmed-corner", -.2, 1.2, 1d, -2d, 3d, SurfacePointDropMode.Closest, true, false)]
    [Arguments("normal", .7, .4, .2, .3, .55, SurfacePointDropMode.Normal, false, true)]
    [Arguments("contact", .7, .4, 0d, .55, .55, SurfacePointDropMode.OnSurface, false, true)]
    public async Task Should_match_native_local_surface_point(string key, double x, double y, double z, double u, double v,
        SurfacePointDropMode mode, bool trimmed, bool rational)
    {
        var reference = await SolidCoreReference.ReadObservations("prepared_geometry", "TEDTOOLKIT_PREPARED_GEOMETRY_REFERENCE");
        var expected = reference["local-" + key];
        var surface = CreateSurface(rational);
        var target = new Point3d(x, y, z);
        var found = surface.TryDropPointFromSeed(target, new(u, v), out var drop, mode, domain: trimmed ? Trim : null);

        await Assert.That(found).IsEqualTo(expected[0] == 1);
        await Assert.That(Math.Abs(drop.Parameters.X - expected[1])).IsLessThan(2e-11);
        await Assert.That(Math.Abs(drop.Parameters.Y - expected[2])).IsLessThan(2e-11);
        await Assert.That(drop.Point.OffsetFrom(new(expected[3], expected[4], expected[5])).Length).IsLessThan(2e-11);
        await Assert.That(Math.Abs(drop.Distance - expected[6])).IsLessThan(2e-11);
        await Assert.That(drop.Point.OffsetFrom(surface.Evaluate(drop.Parameters.X, drop.Parameters.Y)).Length).IsLessThan(2e-14);
        if (mode == SurfacePointDropMode.Normal)
        {
            var (_, su, sv) = surface.EvaluateWithDerivatives(drop.Parameters.X, drop.Parameters.Y);
            await Assert.That(Math.Abs(target.OffsetFrom(drop.Point).Dot(su))).IsLessThan(2e-11);
            await Assert.That(Math.Abs(target.OffsetFrom(drop.Point).Dot(sv))).IsLessThan(2e-11);
        }
    }

    /// <summary>Follows the seed to either of two isolated minima on the same curved surface.</summary>
    [Test]
    [Arguments("left", .2, -.5)]
    [Arguments("right", .8, .5)]
    public async Task Should_keep_the_minimum_in_the_seeded_basin(string side, double u, double x)
    {
        var reference = await SolidCoreReference.ReadObservations("prepared_geometry", "TEDTOOLKIT_PREPARED_GEOMETRY_REFERENCE");
        var expected = reference["local-trough-" + side];
        var trough = new BSplineSurface(2, 1,
            [new(-1, 0, 1), new(-1, 1, 1), new(0, 0, -1), new(0, 1, -1), new(1, 0, 1), new(1, 1, 1)],
            [0, 0, 0, 1, 1, 1], [0, 0, 1, 1]);

        await Assert.That(trough.TryDropPointFromSeed(new(0, .4, .75), new(u, .45), out var drop)).IsTrue();
        await Assert.That(expected[0]).IsEqualTo(1d);
        await Assert.That(Math.Abs(drop.Parameters.X - expected[1])).IsLessThan(2e-8);
        await Assert.That(Math.Abs(drop.Parameters.Y - expected[2])).IsLessThan(2e-8);
        await Assert.That(drop.Point.OffsetFrom(new(x, .4, .25)).Length).IsLessThan(2e-11);
        await Assert.That(Math.Abs(drop.Distance - expected[6])).IsLessThan(2e-11);
    }

    /// <summary>Applies the caller's distance cutoff to the native local foot and rejects a nonnormal clipped witness.</summary>
    [Test]
    public async Task Should_enforce_contact_distance_and_tangent_orthogonality()
    {
        var reference = await SolidCoreReference.ReadObservations("prepared_geometry", "TEDTOOLKIT_PREPARED_GEOMETRY_REFERENCE");
        var expected = reference["local-off-surface"];
        var surface = CreateSurface(false);
        var point = new Point3d(.1, .6, .2);
        var seed = new Point2d(.5, .5);

        await Assert.That(surface.TryDropPointFromSeed(point, seed, out var accepted,
            SurfacePointDropMode.OnSurface, expected[6])).IsTrue();
        await Assert.That(accepted.Distance).IsEqualTo(expected[6]);
        await Assert.That(surface.TryDropPointFromSeed(point, seed, out var refused,
            SurfacePointDropMode.OnSurface, Math.BitDecrement(expected[6]))).IsFalse();
        await Assert.That(refused).IsEqualTo(default(SurfacePointDrop));
        await Assert.That(surface.TryDropPointFromSeed(point, seed, out _, SurfacePointDropMode.Normal, domain: Trim)).IsFalse();
    }

    /// <summary>Rejects nonfinite seeds and invalid search rectangles before evaluation.</summary>
    [Test]
    public async Task Should_validate_the_start_and_domain()
    {
        var surface = CreateSurface(false);
        await Assert.That(() => surface.TryDropPointFromSeed(default, new(double.NaN, 0), out _)).Throws<ArgumentException>();
        await Assert.That(() => surface.TryDropPointFromSeed(default, default, out _, domain: new Bounds2d(.2, .2, .2, .6)))
            .Throws<ArgumentOutOfRangeException>();
    }

    private static BSplineSurface CreateSurface(bool rational) => new(1, 1,
        [default, new(0, 1, 0), new(1, 0, 0), new(1, 1, 0)], [0, 0, 1, 1], [0, 0, 1, 1], rational ? [1, 1, 2, 2] : []);
}
