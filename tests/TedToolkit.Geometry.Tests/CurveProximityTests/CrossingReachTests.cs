namespace TedToolkit.Geometry.Tests;

internal sealed class CrossingReachTests
{
    /// <summary>Ports SolidCore's steep, grazing, and tangential crossing regression at the top of a circle.</summary>
    [Test]
    [Arguments(30d, true)]
    [Arguments(.16, false)]
    [Arguments(0d, false)]
    public async Task Should_enclose_transverse_crossings(double degrees, bool transverse)
    {
        var circle = new Circle3d(Frame3d.Identity, 2);
        var top = new Point3d(0, 2, 0);
        var (sin, cos) = Math.SinCos(degrees * Math.PI / 180);
        var line = new Line3d(top, new(cos, sin, 0));
        var reach = CurveProximity.GetCrossingReach(line, 0, circle, Math.PI / 2, top, 1e-5);
        await Assert.That(reach.HasValue).IsEqualTo(transverse);
        if (reach is not { } distance)
            return;
        await Assert.That(distance >= 2e-5 && distance <= 2.001e-5).IsTrue();
        var stray = CurveProximity.GetTangentDeparture(circle, Math.PI / 2, new(top, new(1, 0, 0)), distance);
        await Assert.That(stray.HasValue && stray.Value < 1e-9).IsTrue();
    }

    /// <summary>Ports SolidCore's tangent departure samples, and checks the bound on both sides of the circle's station.</summary>
    [Test]
    public async Task Should_enclose_departure_from_the_local_tangent()
    {
        var top = new Point3d(0, 1, 0);
        var line = new Line3d(top, new(1, 0, 0));
        var circle = new Circle3d(Frame3d.Identity, 1);
        const double reach = .001;
        var result = CurveProximity.GetTangentDeparture(circle, Math.PI / 2, line, reach);
        await Assert.That(result.HasValue).IsTrue();
        foreach (var angle in new[] { .0005, -.0005, .000999, -.000999 })
            await Assert.That(result!.Value >= 1 - Math.Cos(angle)).IsTrue();
        await Assert.That(result!.Value < 4 * (1 - Math.Cos(reach))).IsTrue();
        var flat = CurveProximity.GetTangentDeparture(line, 0, line, reach);
        await Assert.That(flat.HasValue && flat.Value < 1e-13).IsTrue();
        await Assert.That(CurveProximity.GetTangentDeparture(circle, Math.PI / 2, line, 0)).IsNull();
        await Assert.That(CurveProximity.GetTangentDeparture(circle, Math.PI / 2, line, double.NaN)).IsNull();
    }

    /// <summary>Allows a finite end of each straight edge to terminate one side of the crossing window.</summary>
    [Test]
    public async Task Should_certify_a_crossing_at_the_curve_domain_end()
    {
        var x = new LineSegment3d(default, new(2, 0, 0));
        var y = new LineSegment3d(new(0, -2, 0), default);
        var reach = CurveProximity.GetCrossingReach(x, 0, y, 1, default, 1e-5);
        await Assert.That(reach.HasValue).IsTrue();
        await Assert.That(reach!.Value).IsEqualTo(1e-5).Within(1e-15);
        var departure = CurveProximity.GetTangentDeparture(x, 0, new(default, new(1, 0, 0)), 1e-4);
        await Assert.That(departure.HasValue && departure.Value < 1e-13).IsTrue();
    }
}
