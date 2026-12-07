namespace TedToolkit.Geometry.Tests;

internal sealed class SampleEdgeCurvatureTests
{
    /// <summary>Checks the trimmed edge interval and that a shared start/end vertex yields only one seam sample.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_match_native_edge_stations(bool closed)
    {
        var (body, start) = CurvatureSampleReference.Edge(closed);
        var actual = body.SampleEdgeCurvature(new(0), 5);
        await CurvatureSampleReference.Check(closed ? "curvature-edge-closed" : "curvature-edge-open", actual);
        await Assert.That(actual[0].Point).IsEqualTo(start);
        await Assert.That(actual[^1].Point == start).IsFalse();
    }
}
