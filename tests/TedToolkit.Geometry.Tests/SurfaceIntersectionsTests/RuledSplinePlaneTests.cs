namespace TedToolkit.Geometry.Tests.SurfaceIntersectionsTests;

internal sealed class RuledSplinePlaneTests
{
    /// <summary>Retains the ruling coordinate of a clipped plane section with unequal homogeneous rail weights.</summary>
    [Test]
    [Arguments(false, false)]
    [Arguments(true, true)]
    public async Task Should_trace_a_clipped_ruled_section_in_the_original_spline_charts(bool swap, bool planeFirst)
    {
        var surface = new BSplineSurface(2, 1,
            [new(0, 0, -1), new(0, 1, 1), new(1, .3, -2), new(1, 2, 2), new(2, 0, -3), new(2, 1, 4)],
            [0, 0, 0, 1, 1, 1], [0, 0, 1, 1], [1, 2, .8, 1.5, 1.2, .9]);
        var planeDomain = new Bounds2d(.45, -1, 1.6, 3);
        var plane = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0)).CreatePatch(planeDomain);
        var chart = swap ? surface.SwapUV() : surface;
        var hit = planeFirst
            ? SurfaceIntersections.IntersectSplines(plane, planeDomain, chart, chart.ActiveSurfaceBounds, 1e-8)
            : SurfaceIntersections.IntersectSplines(chart, chart.ActiveSurfaceBounds, plane, planeDomain, 1e-8);
        await Assert.That(hit.Curves.Length).IsEqualTo(1);
        var section = hit.Curves[0];
        var curve = section.Curve;
        var onSurface = planeFirst ? section.SecondParameters : section.FirstParameters;
        var onPlane = planeFirst ? section.FirstParameters : section.SecondParameters;
        await Assert.That(curve.Evaluate(curve.DomainStart).X).IsEqualTo(planeDomain.U.Min).Within(1e-10);
        await Assert.That(curve.Evaluate(curve.DomainEnd).X).IsEqualTo(planeDomain.U.Max).Within(1e-10);
        for (var i = 0; i <= 32; i++)
        {
            var t = double.Lerp(curve.DomainStart, curve.DomainEnd, i / 32d);
            var uv = onSurface.Evaluate(t);
            var witness = onPlane.Evaluate(t);
            var point = curve.Evaluate(t);
            await Assert.That(swap ? uv.Y : uv.X).IsEqualTo(t).Within(1e-13);
            await Assert.That(chart.Evaluate(uv.X, uv.Y).OffsetFrom(point).Length).IsLessThan(1e-10);
            await Assert.That(plane.Evaluate(witness.X, witness.Y).OffsetFrom(point).Length).IsLessThan(1e-10);
        }
    }
}
