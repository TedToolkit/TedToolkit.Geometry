namespace TedToolkit.Geometry.Tests;

internal sealed class WeldBeadEndRampTests
{
    [Test]
    [Arguments("square")]
    [Arguments("taper-from-start")]
    [Arguments("taper-from-end")]
    [Arguments("round-from-start")]
    [Arguments("round-from-end")]
    [Arguments("round-zero-run")]
    [Arguments("taper-zero-run")]
    public async Task Should_match_native_end_shares_and_surface_stations(string key)
    {
        var sample = (await SolidCoreReference.ReadRecord("weld_bead_end_ramps", "TEDTOOLKIT_WELD_BEAD_END_RAMPS_REFERENCE", key)).Record;
        var shape = Enum.Parse<WeldBeadEnd>(sample.GetProperty("shape").GetString()!);
        var ramp = new WeldBeadEndRamp(sample.GetProperty("tip").GetDouble(), sample.GetProperty("full").GetDouble(), shape);
        foreach (var station in sample.GetProperty("samples").EnumerateArray())
        {
            var parameter = station[0].GetDouble();
            var leader = ramp.GetLeaderParameter(parameter);
            await Assert.That(ramp.GetSectionShare(parameter)).IsEqualTo(station[1].GetDouble()).Within(1e-12);
            await Assert.That(leader).IsEqualTo(station[2].GetDouble()).Within(1e-12);
            await Assert.That(ramp.GetSectionShare(leader)).IsEqualTo(station[3].GetDouble()).Within(1e-10);
        }
    }
}
