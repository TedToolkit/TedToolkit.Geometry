namespace TedToolkit.Geometry.Tests.BSplineSurfaceTests;

internal sealed class TryFindFarthestPointFromSeedTests
{
    /// <summary>Finds the interior maximum on the quadratic bowl from the exact maximum and a nearby seed.</summary>
    [Test]
    [Arguments("at-seed", .5, .5, true)]
    [Arguments("interior", .55, .45, false)]
    public async Task Should_return_the_local_maximum_on_a_curved_surface(string key, double u, double v, bool nativeMaximum)
    {
        var expected = await ReadNative(key);
        var surface = Bowl();
        var target = new Point3d(0, 0, 1.25);

        await Assert.That(surface.TryFindFarthestPointFromSeed(target, new(u, v), out var drop)).IsTrue();
        await Assert.That(drop.Point.OffsetFrom(default).Length).IsLessThan(2e-11);
        await Assert.That(drop.Distance).IsEqualTo(1.25).Within(2e-12);
        if (nativeMaximum)
        {
            await Assert.That(drop.Parameters.X).IsEqualTo(expected[1]).Within(2e-11);
            await Assert.That(drop.Parameters.Y).IsEqualTo(expected[2]).Within(2e-11);
            await Assert.That(drop.Distance).IsEqualTo(expected[6]).Within(2e-12);
        }
        else
        {
            await Assert.That(expected[6]).IsEqualTo(1).Within(2e-12);
            await Assert.That(drop.Distance).IsGreaterThan(expected[6]);
        }
    }

    /// <summary>Ascends along the active rectangle to the constrained edge and corner witnesses.</summary>
    [Test]
    [Arguments("edge")]
    [Arguments("corner")]
    public async Task Should_find_a_constrained_maximum_when_native_refinement_stops_short(string key)
    {
        var expected = await ReadNative(key);
        var edge = key == "edge";
        var surface = edge ? Bowl() : Plane();
        var target = edge ? new Point3d(0, -.8, 1.5) : new Point3d(-.4, -.2, .3);
        var domain = edge ? new Bounds2d(.25, .25, .75, .75) : new Bounds2d(.25, .125, .875, .75);
        var seed = edge ? new Point2d(.52, .7) : new Point2d(.77, .6);
        var extremum = edge ? new Point2d(.5, .75) : domain.Max;

        await Assert.That(surface.TryFindFarthestPointFromSeed(target, seed, out var drop, domain)).IsTrue();
        await Assert.That(drop.Parameters.X).IsEqualTo(extremum.X).Within(2e-11);
        await Assert.That(drop.Parameters.Y).IsEqualTo(extremum.Y).Within(2e-11);
        var exact = edge ? new Point3d(0, .5, .25) : new Point3d(.875, .75, 0);
        await Assert.That(drop.Distance).IsEqualTo(exact.OffsetFrom(target).Length).Within(2e-12);
        await Assert.That(drop.Distance).IsGreaterThan(expected[6]);
    }

    /// <summary>Rejects the stationary minimum accepted by the native normal-equation solve.</summary>
    [Test]
    public async Task Should_decline_a_stationary_minimum_at_the_seed()
    {
        var expected = await ReadNative("stationary-minimum");
        await Assert.That(expected[1]).IsEqualTo(.45);
        await Assert.That(expected[2]).IsEqualTo(.35);
        await Assert.That(Plane().TryFindFarthestPointFromSeed(new(.45, .35, .5), new(.45, .35), out var drop)).IsFalse();
        await Assert.That(drop).IsEqualTo(default(SurfacePointDrop));
    }

    private static BSplineSurface Plane() => new(1, 1, [default, new(0, 1, 0), new(1, 0, 0), new(1, 1, 0)],
        [0, 0, 1, 1], [0, 0, 1, 1]);

    private static BSplineSurface Bowl() => new(2, 2,
        [new(-1, -1, 2), new(-1, 0, 0), new(-1, 1, 2), new(0, -1, 0), new(0, 0, -2), new(0, 1, 0),
            new(1, -1, 2), new(1, 0, 0), new(1, 1, 2)], [0, 0, 0, 1, 1, 1], [0, 0, 0, 1, 1, 1]);

    private static async Task<double[]> ReadNative(string key)
    {
        var reference = await SolidCoreReference.ReadObservations("prepared_geometry", "TEDTOOLKIT_PREPARED_GEOMETRY_REFERENCE");
        return reference["local-maximum-" + key];
    }
}
