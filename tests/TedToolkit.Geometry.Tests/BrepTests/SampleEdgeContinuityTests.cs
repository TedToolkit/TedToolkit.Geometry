namespace TedToolkit.Geometry.Tests;

internal sealed class SampleEdgeContinuityTests
{
    /// <summary>Checks sampling across the trimmed edge interval with its two endpoints included.</summary>
    [Test]
    public async Task Should_measure_the_native_edge_stations()
    {
        var body = SeamContinuityReference.EdgeBody();
        var stations = body.SampleEdgeContinuity(new(0), new(new(0), false), new(new(1), false), 3);
        await SeamContinuityReference.CheckStations("edge-samples", stations);
    }
}
