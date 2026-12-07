namespace TedToolkit.Geometry.Tests;

internal sealed class GetEdgeCurvatureTests
{
    /// <summary>Checks that point queries on trimmed and closed edges use the support's curve parameter.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_match_the_native_support_parameter(bool closed)
    {
        var (body, _) = CurvatureSampleReference.Edge(closed);
        var sample = body.GetEdgeCurvature(new(0), 4);
        await CurvatureSampleReference.Check(closed ? "curvature-edge-closed-middle" : "curvature-edge-open-middle",
            sample is { } value ? [value] : []);
    }
}
