namespace TedToolkit.Geometry.Tests.BSplineSurfaceTests;

internal sealed class SeededKnotExtremaTests
{
    /// <summary>Refines from either side to the native spatial witness on the two-sided roof ridge.</summary>
    [Test]
    [Arguments("closest", .32, .39)]
    [Arguments("closest", .68, .39)]
    [Arguments("farthest", .72, .85)]
    [Arguments("farthest", .28, .85)]
    public async Task Should_refine_a_local_extremum_to_the_repeated_knot(string key, double u, double v)
    {
        var reference = await SolidCoreReference.ReadObservations("prepared_geometry", "TEDTOOLKIT_PREPARED_GEOMETRY_REFERENCE");
        var expected = reference["crease-" + key];
        var roof = Roof(.5, 1, .5, 0);
        var seed = new Point2d(u, v);
        var farthest = key == "farthest";
        var target = farthest ? new Point3d(0, .2, -2) : new Point3d(0, .35, 2);
        var found = farthest ? roof.TryFindFarthestPointFromSeed(target, seed, out var drop)
            : roof.TryDropPointFromSeed(target, seed, out drop);

        await Assert.That(found).IsTrue();
        await Assert.That(drop.Parameters.X).IsEqualTo(.5);
        await Assert.That(drop.Point.OffsetFrom(new(expected[8], expected[9], expected[10])).Length).IsLessThan(2e-11);
        await Assert.That(drop.Distance).IsEqualTo(expected[11]).Within(2e-12);
        if (farthest)
            await Assert.That(drop.Distance).IsGreaterThan(expected[7]);
        else
            await Assert.That(drop.Distance).IsEqualTo(expected[7]).Within(1e-8);
    }

    /// <summary>Tests all incident pieces when two knot lines meet at the closest point.</summary>
    [Test]
    public async Task Should_find_the_apex_at_two_knot_lines()
    {
        var points = (from x in new[] { -1d, 0, 1 } from y in new[] { -1d, 0, 1 }
            select new Point3d(x, y, 1 - Math.Abs(x) - Math.Abs(y))).ToArray();
        double[] knots = [0, 0, .5, 1, 1];
        var surface = new BSplineSurface(1, 1, points, knots, knots);

        await Assert.That(surface.TryDropPointFromSeed(new(0, 0, 2), new(.24, .65), out var drop)).IsTrue();
        await Assert.That(drop.Parameters).IsEqualTo(new Point2d(.5, .5));
        await Assert.That(drop.Distance).IsEqualTo(1d);
    }

    /// <summary>Refuses a right-hand maximum at the knot when following the left piece increases the distance.</summary>
    [Test]
    public async Task Should_require_the_extremum_to_hold_on_both_sides()
    {
        var surface = Roof(.5, 0, 0, -1, first: 1);
        var target = new Point3d(0, .3, -1);

        await Assert.That(surface.TryFindFarthestPointFromSeed(target, new(.5, 1), out var drop)).IsTrue();
        await Assert.That(drop.Parameters).IsEqualTo(new Point2d(0, 1));
        await Assert.That(drop.Point).IsEqualTo(new Point3d(-1, 1, 1));
    }

    private static BSplineSurface Roof(double left, double ridge, double right, double end, double first = 0)
    {
        double[] heights = [first, left, ridge, right, end];
        var controls = heights.SelectMany((height, i) => new Point3d[]
            { new(-1 + .5 * i, 0, height), new(-1 + .5 * i, 1, height) }).ToArray();
        return new(2, 1, controls, [0, 0, 0, .5, .5, 1, 1, 1], [0, 0, 1, 1]);
    }
}
