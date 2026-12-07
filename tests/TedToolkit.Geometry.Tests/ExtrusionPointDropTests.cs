namespace TedToolkit.Geometry.Tests;

internal sealed class ExtrusionPointDropTests
{
    /// <summary>Compares the position, distance, and authored parameters with SolidCore's perpendicular drop.</summary>
    [Test]
    [Arguments(0)]
    [Arguments(1)]
    [Arguments(2)]
    [Arguments(3)]
    [Arguments(4)]
    public async Task Should_match_pinned_perpendicular_drops(int scenario)
    {
        var native = (await CurvatureSampleReference.Read())[$"extrusion-point-drop-{scenario}"];
        var (profile, interval, target) = Fixture(scenario);
        var sweep = scenario == 1 ? new Vector3d(0, 0, -2) : new(0, 0, 2);
        var extrusion = new LinearExtrusionSurface3d(profile, sweep);
        var domain = new Bounds2d(interval.Min, -.5, interval.Max, 1.5);
        var form = extrusion.ToMappedSplineForm(domain, swapAxes: scenario is 1 or 4);

        await Assert.That(form.TryDropPoint(target, out var drop)).IsTrue();
        var bestIndex = Enumerable.Range(0, (int)native[0]).Select(i => 1 + 6 * i).MinBy(i => native[i + 5]);
        var point = new Point3d(native[bestIndex + 2], native[bestIndex + 3], native[bestIndex + 4]);
        var u = scenario == 4 ? native[bestIndex] : Radians(native[bestIndex]);
        var uDifference = drop.Parameters.X - u;
        await Assert.That(drop.Point.OffsetFrom(point).Length).IsLessThan(5e-7);
        await Assert.That(drop.Distance).IsEqualTo(native[bestIndex + 5]).Within(5e-7);
        await Assert.That(Math.Abs(scenario is 0 or 1 ? Math.IEEERemainder(uDifference, Math.Tau) : uDifference)).IsLessThan(5e-7);
        await Assert.That(drop.Parameters.Y).IsEqualTo(native[bestIndex + 1]).Within(2e-12);
        await Assert.That(drop.Point.OffsetFrom(extrusion.Evaluate(drop.Parameters.X, drop.Parameters.Y)).Length).IsLessThan(1e-13);
    }

    /// <summary>Checks inversion on a seam, rejection outside tolerance, and an oblique extrusion.</summary>
    [Test]
    [Arguments(0)]
    [Arguments(1)]
    [Arguments(2)]
    public async Task Should_invert_points_in_the_authored_rectangle(int scenario)
    {
        var native = (await CurvatureSampleReference.Read())[$"extrusion-point-inversion-{scenario}"];
        var circle = new Circle3d(Frame3d.Identity, 2);
        var sweep = scenario == 2 ? new Vector3d(.4, .6, 2) : new(0, 0, 2);
        var extrusion = new LinearExtrusionSurface3d(circle, sweep);
        var target = new Point3d(native[0], native[1], native[2]);
        var expected = new Point2d(scenario == 2 ? Radians(57) : Math.Tau, .65);
        var hit = extrusion.TryDropPoint(target, new(0, -.5, Math.Tau, 1.5), out var drop,
            SurfacePointDropMode.OnSurface, preferredParameters: expected);

        await Assert.That(hit).IsEqualTo(scenario != 1);
        if (scenario < 2)
            await Assert.That(hit).IsEqualTo(native[3] != 0);
        if (!hit)
        {
            await Assert.That(drop).IsEqualTo(default(SurfacePointDrop));
            return;
        }

        if (native[3] != 0)
        {
            await Assert.That(Math.Abs(Math.IEEERemainder(drop.Parameters.X - Radians(native[4]), Math.Tau))).IsLessThan(1e-7);
            await Assert.That(drop.Parameters.Y).IsEqualTo(native[5]).Within(1e-8);
        }
        await Assert.That(drop.Parameters.X).IsEqualTo(expected.X).Within(2e-12);
        await Assert.That(drop.Parameters.Y).IsEqualTo(expected.Y).Within(2e-12);
        await Assert.That(drop.Distance).IsLessThan(1e-12);
        await Assert.That(drop.HasMultipleSolutions).IsEqualTo(scenario == 0);
    }

    /// <summary>Checks constrained minima when the sweep is oblique to a line profile.</summary>
    [Test]
    [Arguments(2.8, -.2, 1, .3)]
    [Arguments(1.5, 2, .25, 1)]
    public async Task Should_find_the_nearest_edge_on_an_oblique_extrusion(double x, double y, double u, double v)
    {
        var extrusion = new LinearExtrusionSurface3d(new LineSegment3d(default, new(2, 0, 0)), new(1, 1, 0));
        await Assert.That(extrusion.TryDropPoint(new(x, y, 1), new(0, 0, 1, 1), out var drop)).IsTrue();
        await Assert.That(drop.Parameters.X).IsEqualTo(u).Within(2e-12);
        await Assert.That(drop.Parameters.Y).IsEqualTo(v).Within(2e-12);
        await Assert.That(drop.Distance).IsEqualTo(extrusion.Evaluate(u, v).OffsetFrom(new(x, y, 1)).Length).Within(1e-12);
        await Assert.That(drop.HasMultipleSolutions).IsFalse();
    }

    /// <summary>Checks a free cyclic solution and separate branches of a coplanar extrusion.</summary>
    [Test]
    public async Task Should_use_the_hint_for_equivalent_extrusion_parameters()
    {
        var circle = new Circle3d(Frame3d.Identity, 1);
        var domain = new Bounds2d(0, -2, Math.Tau, 2);
        var cylindrical = new LinearExtrusionSurface3d(circle, new(0, 0, 1));
        await Assert.That(cylindrical.TryDropPoint(new(0, 0, .3), domain, out var free, preferredParameters: new(1.1, .3))).IsTrue();
        await Assert.That(free.Parameters.X).IsEqualTo(1.1).Within(2e-12);
        await Assert.That(free.Distance).IsEqualTo(1).Within(2e-12);
        await Assert.That(free.HasMultipleSolutions).IsTrue();

        var planar = new LinearExtrusionSurface3d(circle, new(1, 0, 0));
        var point = new Point3d(0, .5, 0);
        await Assert.That(planar.TryDropPoint(point, domain, out var branch, SurfacePointDropMode.OnSurface,
            preferredParameters: new(2.6, .8))).IsTrue();
        await Assert.That(branch.Parameters.X).IsEqualTo(5 * Math.PI / 6).Within(2e-12);
        await Assert.That(branch.Parameters.Y).IsEqualTo(Math.Sqrt(.75)).Within(2e-12);
        await Assert.That(branch.HasMultipleSolutions).IsTrue();
    }

    /// <summary>Checks that normal-mode parameters are mapped back from a transposed spline.</summary>
    [Test]
    public async Task Should_return_a_normal_drop_in_the_authored_axis_order()
    {
        var extrusion = new LinearExtrusionSurface3d(new LineSegment3d(default, new(2, 0, 0)), new(1, 1, 0));
        var form = extrusion.ToMappedSplineForm(new(0, 0, 1, 2), swapAxes: true);
        var expected = new Point2d(.3, .45);
        var target = extrusion.Evaluate(expected.X, expected.Y).Along(new(0, 0, 3), 1);
        await Assert.That(form.TryDropPoint(target, out var drop, SurfacePointDropMode.Normal, preferredParameters: expected)).IsTrue();
        await Assert.That(drop.Parameters.X).IsEqualTo(expected.X).Within(2e-12);
        await Assert.That(drop.Parameters.Y).IsEqualTo(expected.Y).Within(2e-12);
        await Assert.That(drop.Distance).IsEqualTo(3).Within(1e-12);
        await Assert.That(() => form.TryDropPoint(target, out _, cancellationToken: new(true))).Throws<OperationCanceledException>();
    }

    private static (ICurve3d Profile, ParameterInterval Interval, Point3d Target) Fixture(int scenario) => scenario switch
    {
        0 => (new Circle3d(Frame3d.Identity, 2), new(0, Math.Tau), new(3, 4, .7)),
        1 => (new Circle3d(Frame3d.Identity, 2), new(0, Math.Tau), new(-4, 3, 3)),
        2 => (new Ellipse3d(Frame3d.Identity, 4, 1), new(Radians(-40), Radians(80)), new(0, -3, 4)),
        3 => (new Ellipse3d(Frame3d.Identity, 4, 1), new(Radians(20), Radians(325)), new(.5, .7, .4)),
        _ => (new BSplineCurve(2, [default, new(1, 1, 0), new(2, 0, 0)], [0, 0, 0, 1, 1, 1], [1, 2, 4]),
            new(0, 1), new(1, .75, .9)),
    };

    private static double Radians(double degrees) => degrees * (Math.PI / 180);
}
