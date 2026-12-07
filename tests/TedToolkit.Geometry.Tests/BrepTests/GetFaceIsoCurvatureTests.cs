namespace TedToolkit.Geometry.Tests;

internal sealed class GetFaceIsoCurvatureTests
{
    /// <summary>Checks one isoparametric station on cylinder, pole-bearing, and repeated-knot supports.</summary>
    [Test]
    [Arguments("cylinder", SurfaceParameterAxis.U)]
    [Arguments("pole", SurfaceParameterAxis.V)]
    [Arguments("crease", SurfaceParameterAxis.U)]
    public async Task Should_match_the_native_face_query(string name, SurfaceParameterAxis axis)
    {
        var body = CurvatureSampleReference.Face(CurvatureSampleReference.Surface(name));
        var sample = body.GetFaceIsoCurvature(new(0), new(.5, .5), axis);
        await CurvatureSampleReference.Check($"iso-{name}-middle", sample is { } value ? [value] : []);
    }

    /// <summary>Checks that reversing the chart and exchanging its axes preserves the physical curvature vector.</summary>
    [Test]
    public async Task Should_preserve_curvature_on_the_native_opposite_face()
    {
        var surface = CurvatureSampleReference.Surface("cylinder");
        var original = CurvatureSampleReference.Face(surface).GetFaceIsoCurvature(new(0), new(.25, .6), SurfaceParameterAxis.U);
        var oppositeUse = CurvatureSampleReference.Face(surface, reversed: true)
            .GetFaceIsoCurvature(new(0), new(.25, .6), SurfaceParameterAxis.U);
        var swapped = CurvatureSampleReference.Face(surface.SwapUV())
            .GetFaceIsoCurvature(new(0), new(.6, .25), SurfaceParameterAxis.V);
        await Assert.That(oppositeUse).IsEqualTo(original);
        await CurvatureSampleReference.Check("iso-cylinder-opposite", swapped is { } value ? [value] : []);
        await CurvatureSampleReference.Check("iso-cylinder-opposite", original is { } source ? [source] : []);
    }

    /// <summary>Checks a pole where one axis retains a tangent but the full surface frame is undefined.</summary>
    [Test]
    [Arguments(SurfaceParameterAxis.U)]
    [Arguments(SurfaceParameterAxis.V)]
    public async Task Should_return_no_curvature_at_a_surface_pole(SurfaceParameterAxis axis)
    {
        var body = CurvatureSampleReference.Face(CurvatureSampleReference.Surface("pole"));
        await Assert.That(body.GetFaceIsoCurvature(new(0), new(.5, 0), axis)).IsNull();
    }
}
