namespace TedToolkit.Geometry.Tests;

internal sealed class ClearsLoopGapTests
{
    /// <summary>Compares whole-patch and isoparametric certificates, including a bump between close endpoints.</summary>
    [Test]
    [Arguments(0, 0d, 0d, 1d, .5, .0011)]
    [Arguments(1, .002, 0d, 1d, .5, .0011)]
    [Arguments(2, 0d, .1, .9, .5002, .0011)]
    [Arguments(3, .002, 0d, 1d, .501, .0015)]
    [Arguments(4, 0d, .1, .9, .5002, .0011)]
    public async Task Should_enclose_the_whole_parameter_bridge(int scenario, double bump, double from, double to, double endV, double tolerance)
    {
        var native = (await CurvatureSampleReference.Read())[$"brep-loop-uv-bridge-{scenario}"];
        var support = new BSplineSurface(2, 1,
            [new(0, 0, 0), new(0, 1, 0), new(.0005, 0, bump), new(.0005, 1, bump), new(.001, 0, 0), new(.001, 1, 0)],
            [0, 0, 0, 1, 1, 1], [0, 0, 1, 1], scenario == 4 ? [1, 1, .6, .6, 1, 1] : []);
        var a = support.Evaluate(from, .5);
        var b = support.Evaluate(to, endV);

        await Assert.That(b.OffsetFrom(a).Length).IsLessThan(tolerance);
        await Assert.That(SurfaceCertification.ClearsLoopGap(support, new(from, .5, to, endV), a, b, tolerance))
            .IsEqualTo(native[0] != 0);
        await Assert.That(SurfaceCertification.ClearsLoopGap(support.SwapUV(), new(.5, from, endV, to), a, b, tolerance))
            .IsEqualTo(native[0] != 0);
    }
}
