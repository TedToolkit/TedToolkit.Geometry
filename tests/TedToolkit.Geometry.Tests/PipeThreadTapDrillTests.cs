using System.Text.Json;

namespace TedToolkit.Geometry.Tests;

internal sealed class PipeThreadTapDrillTests
{
    private const string Fixture = "pipe_thread_tap_drills";
    private const string Override = "TEDTOOLKIT_PIPE_THREAD_TAP_DRILLS_REFERENCE";

    [Test]
    [Arguments(IsoPipeThreadSeries.G, 12)]
    [Arguments(IsoPipeThreadSeries.R, 9)]
    [Arguments(IsoPipeThreadSeries.Rc, 0)]
    [Arguments(IsoPipeThreadSeries.Rp, 9)]
    public async Task Should_match_iso_table_drills_gauge_fallbacks_and_internal_class_ranges(IsoPipeThreadSeries series, int expectedTableCount)
    {
        var rows = await Read(series.ToString());
        var sizes = IsoPipeThreadCatalogue.GetSizes(series);
        await Assert.That(sizes.Length).IsEqualTo(rows.GetArrayLength());
        var tableCount = 0;
        for (var i = 0; i < sizes.Length; i++)
        {
            var size = sizes[i];
            var row = rows[i];
            var note = size.ToString();
            await Assert.That(note).IsEqualTo(row.GetProperty("name").GetString());
            var profile = PipeThreadTapDrills.GetDefault(size);
            await MatchDrill(profile, row, note);
            if (PipeThreadTapDrills.TryGetIso2306(size, out var table))
            {
                tableCount++;
                await Assert.That(table).IsEqualTo(profile);
            }
            await MatchRange(() => PipeThreadTapDrills.GetRange(size), row.GetProperty("defaultRange"), note);
            foreach (var entry in row.GetProperty("classes").EnumerateArray())
            {
                var name = entry.GetProperty("class").GetProperty("name").GetString();
                await Assert.That(IsoPipeThreadGeometry.TryParseClass(name, out var toleranceClass)).IsTrue();
                await MatchRange(() => PipeThreadTapDrills.GetRange(size, toleranceClass), entry.GetProperty("result"), note);
            }
        }
        await Assert.That(tableCount).IsEqualTo(expectedTableCount);
    }

    [Test]
    [Arguments(AmericanPipeThreadSeries.Npt)]
    [Arguments(AmericanPipeThreadSeries.Nptf)]
    [Arguments(AmericanPipeThreadSeries.Npsm)]
    [Arguments(AmericanPipeThreadSeries.Npsl)]
    public async Task Should_match_american_taper_and_straight_drill_diameters_and_class_ranges(AmericanPipeThreadSeries series)
    {
        var rows = await Read(AmericanPipeThreadCatalogue.GetSymbol(series));
        var sizes = AmericanPipeThreadCatalogue.GetSizes(series);
        await Assert.That(sizes.Length).IsEqualTo(rows.GetArrayLength());
        for (var i = 0; i < sizes.Length; i++)
        {
            var size = sizes[i];
            var row = rows[i];
            var note = size.ToString();
            await Assert.That(note).IsEqualTo(row.GetProperty("name").GetString());
            await MatchDrill(PipeThreadTapDrills.GetDefault(size), row, note);
            await MatchRange(() => PipeThreadTapDrills.GetRange(size), row.GetProperty("defaultRange"), note);
            foreach (var entry in row.GetProperty("classes").EnumerateArray())
            {
                var name = entry.GetProperty("class").GetProperty("name").GetString();
                await Assert.That(AmericanPipeThreadGeometry.TryParseClass(name, out var toleranceClass)).IsTrue();
                await MatchRange(() => PipeThreadTapDrills.GetRange(size, toleranceClass), entry.GetProperty("result"), note);
            }
        }
    }

    [Test]
    public async Task Should_match_the_hose_coupling_drill_diameters_and_support_for_handbook_fits()
    {
        var rows = await Read("NPSH");
        var sizes = HoseThreadCatalogue.GetSizes(HoseThreadSeries.Npsh);
        await Assert.That(sizes.Length).IsEqualTo(rows.GetArrayLength());
        for (var i = 0; i < sizes.Length; i++)
        {
            var size = sizes[i];
            var row = rows[i];
            var note = size.ToString();
            await MatchDrill(PipeThreadTapDrills.GetDefault(size), row, note);
            await MatchRange(() => PipeThreadTapDrills.GetRange(size), row.GetProperty("defaultRange"), note);
            foreach (var entry in row.GetProperty("classes").EnumerateArray())
            {
                var side = entry.GetProperty("class").GetProperty("side").GetString() == "internal" ? ThreadSide.Internal : ThreadSide.External;
                await MatchRange(() => PipeThreadTapDrills.GetRange(size, side), entry.GetProperty("result"), note);
            }
        }
    }

    private static async Task MatchDrill(PipeTapDrill actual, JsonElement row, string note)
    {
        var expected = row.GetProperty("default");
        await Assert.That(actual.DiameterMillimetres).IsEqualTo(expected.GetProperty("diameter_mm").GetDouble()).Because(note);
        byte? table = expected.GetProperty("from_table").GetString() switch { "g" => 5, "rp" => 6, _ => null };
        await Assert.That(actual.Iso2306Table).IsEqualTo(table).Because(note);
        var drillRows = row.GetProperty("drills");
        await Assert.That(drillRows.GetArrayLength()).IsEqualTo(table.HasValue ? 1 : 0);
        if (!table.HasValue)
        {
            await Assert.That(actual.IsMarkedOutsideIsoR235).IsFalse();
            return;
        }
        var drill = drillRows[0].GetProperty("drill");
        await Assert.That(actual.IsMarkedOutsideIsoR235).IsEqualTo(drill.GetProperty("not_in_iso_r_235").GetBoolean()).Because(note);
    }

    private static async Task MatchRange(Func<PipeTapDrillRange> evaluate, JsonElement expected, string note)
    {
        if (expected.ValueKind == JsonValueKind.Object && expected.TryGetProperty("refusal", out var refusal))
        {
            if (refusal.GetString() == "ClassNotOffered")
                await Assert.That(evaluate).Throws<KeyNotFoundException>().Because(note);
            else
                await Assert.That(evaluate).Throws<ArgumentException>().Because(note);
            return;
        }
        var result = evaluate();
        await Assert.That(result.MinimumMillimetres).IsEqualTo(expected[0].GetDouble()).Within(1e-12).Because(note);
        await Assert.That(result.MaximumMillimetres).IsEqualTo(expected[1].GetDouble()).Within(1e-12).Because(note);
    }

    private static async Task<JsonElement> Read(string key) => (await SolidCoreReference.ReadRecord(Fixture, Override, key)).Record;
}
