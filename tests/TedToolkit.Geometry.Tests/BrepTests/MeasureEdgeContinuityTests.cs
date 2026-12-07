namespace TedToolkit.Geometry.Tests;

internal sealed class MeasureEdgeContinuityTests
{
    /// <summary>Checks that the B-rep query resolves the edge and the two explicitly selected face uses.</summary>
    [Test]
    public async Task Should_measure_the_native_edge_station()
    {
        var body = SeamContinuityReference.EdgeBody();
        var measure = body.MeasureEdgeContinuity(new(0), .4, new(new(0), false), new(new(1), false));
        await SeamContinuityReference.CheckMeasure("edge", measure);
    }
}
