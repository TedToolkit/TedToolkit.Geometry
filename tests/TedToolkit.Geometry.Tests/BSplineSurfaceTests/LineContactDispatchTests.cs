namespace TedToolkit.Geometry.Tests.BSplineSurfaceTests;

internal sealed class LineContactDispatchTests
{
    [Test]
    public async Task Should_preserve_near_contacts_closed_endpoints_and_line_overlaps()
    {
        var surface = new BSplineSurface(2, 1, [new(0, 0, .25), new(0, 1, .25), new(.5, 0, -.25), new(.5, 1, -.25),
            new(1, 0, .25), new(1, 1, .25)], [0, 0, 0, 1, 1, 1], [0, 0, 1, 1]);
        var direction = new Vector3d(1, 0, 0);
        var clear = surface.IntersectCurve(new Line3d(new(-1, .5, -.01), direction), .001, new(1, 2));
        await Assert.That(clear.Points.Length).IsEqualTo(0);
        await Assert.That(clear.Overlaps.Length).IsEqualTo(0);

        var near = surface.IntersectCurve(new Line3d(new(-1, .5, -.0005), direction), .001, new(1, 2));
        await Assert.That(near.Points.Length).IsEqualTo(1);
        await Assert.That(near.Points[0].CurveParameter).IsEqualTo(1.5).Within(1e-10);
        await Assert.That(near.Points[0].Distance).IsEqualTo(.0005).Within(1e-10);

        var endpoint = surface.IntersectCurve(new Line3d(new(-1, .5, .0625), direction), .001, new(1, 1.25));
        await Assert.That(endpoint.Points.Length).IsEqualTo(1);
        await Assert.That(endpoint.Points[0].CurveParameter).IsEqualTo(1.25).Within(1e-10);

        var overlap = surface.IntersectCurve(new Line3d(new(.5, -1, 0), new(0, 1, 0)), 1e-6, new(1, 2));
        await Assert.That(overlap.Points.Length).IsEqualTo(0);
        await Assert.That(overlap.Overlaps.Length).IsEqualTo(1);
        await Assert.That(overlap.Overlaps[0].CurveParameters).IsEqualTo(new ParameterInterval(1, 2));
    }
}
