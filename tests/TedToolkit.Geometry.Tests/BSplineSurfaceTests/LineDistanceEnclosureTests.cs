namespace TedToolkit.Geometry.Tests.BSplineSurfaceTests;

internal sealed class LineDistanceEnclosureTests
{
    [Test]
    [Arguments(1d)]
    [Arguments(1e180)]
    public async Task Should_enclose_a_skew_lines_feet_and_prove_a_coplanar_miss(double scale)
    {
        var surface = new BSplineSurface(1, 1, [new(2, -.25, 0), new(2, .25, 0), new(3, -.25, 0), new(3, .25, 0)],
            [0, 0, 1, 1], [0, 0, 1, 1]);
        var domain = new Bounds2d(0, 0, 1, 1);
        var line = new Line3d(default, new(scale, scale, 0));
        await Assert.That(surface.TryEncloseLineDistances(line, domain, out var distances, out var parameters)).IsTrue();
        await Assert.That(distances.Min).IsGreaterThan(1.2);
        await Assert.That(distances.Contains(1.75 / Math.Sqrt(2), 1e-14)).IsTrue();
        await Assert.That(distances.Contains(3.25 / Math.Sqrt(2), 1e-14)).IsTrue();
        await Assert.That(parameters.Contains(.875 / scale, 1e-14 / scale)).IsTrue();
        await Assert.That(parameters.Contains(1.625 / scale, 1e-14 / scale)).IsTrue();
        var result = surface.CertifyLineIntersection(line, domain, new(-10 / scale, 10 / scale));
        await Assert.That(result.Status).IsEqualTo(SplineLineIntersectionStatus.Excluded);
    }
}
