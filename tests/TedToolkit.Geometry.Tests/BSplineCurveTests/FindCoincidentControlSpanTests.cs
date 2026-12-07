namespace TedToolkit.Geometry.Tests.BSplineCurveTests;

internal sealed class FindCoincidentControlSpanTests
{
    /// <summary>Compares exact, threshold, separated, globally point-sized and rational control spans with SolidCore.</summary>
    [Test]
    [Arguments(0, 0d)]
    [Arguments(1, 1e-6)]
    [Arguments(2, 1.01e-6)]
    [Arguments(3, 0d)]
    [Arguments(4, .5e-6)]
    public async Task Should_match_the_native_coincident_control_decision(int scenario, double gap)
    {
        var native = (await CurvatureSampleReference.Read())[$"spline-coincident-controls-{scenario}"];
        Point3d[] controls = scenario == 3 ? [default, default, default, default] :
            [new(-1, 0, 0), default, new(gap, 0, 0), new(1, 0, 0)];
        var curve = new BSplineCurve(1, controls, [0, 0, .25, .75, 1, 1],
            scenario == 4 ? [1, .5, 2, 1] : []);
        var result = curve.FindCoincidentControlSpan(1e-6);
        await Assert.That(result.HasValue).IsEqualTo(native[0] != 0);
        if (result is { } span)
            await Assert.That(span).IsEqualTo(new ParameterInterval(.25, .75));
    }
}
