using System.Text.Json;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Tests.ThreadCatalogueRecordTests;

namespace TedToolkit.Geometry.Tests;

internal sealed class ThreadCatalogueDrillRecordTests
{
    private const string Fixture = "thread_catalogue_drills";
    private const string Override = "TEDTOOLKIT_THREAD_CATALOGUE_DRILLS_REFERENCE";

    [Test]
    [Arguments("metric-coarse")]
    [Arguments("metric-fine")]
    [Arguments("metric-minimum")]
    [Arguments("metric-off-list")]
    [Arguments("metric-off-table")]
    [Arguments("metric-precise")]
    [Arguments("mj")]
    [Arguments("unc-quarter")]
    [Arguments("unf-half")]
    [Arguments("unf-number")]
    [Arguments("unc-number")]
    [Arguments("unc-half")]
    [Arguments("unc-seven-eighths")]
    [Arguments("unc-one-inch")]
    [Arguments("unc-mixed-whole")]
    [Arguments("unc-class3-no-hole")]
    [Arguments("unified-off-list")]
    [Arguments("unj")]
    [Arguments("sti")]
    [Arguments("g")]
    [Arguments("r")]
    [Arguments("rp")]
    [Arguments("rc")]
    [Arguments("npt")]
    [Arguments("npsh")]
    [Arguments("pg")]
    [Arguments("knuckle")]
    [Arguments("square")]
    [Arguments("acme")]
    [Arguments("custom")]
    [Arguments("custom-trapezoidal")]
    [Arguments("bad")]
    public async Task Should_match_the_published_drill_rows_and_default_selection_after_json_round_trip(string key)
    {
        var (native, _) = await SolidCoreReference.ReadRecord(Fixture, Override, key);
        var name = native.GetProperty("designation").GetString();
        var expected = native.GetProperty("drills");
        var found = ThreadCatalogueOperations.TryGetTapDrills(name, out var drills, out var refusal);
        await Assert.That(found).IsEqualTo(expected.ValueKind != JsonValueKind.Null);
        var differences = new List<string>();
        if (found)
        {
            var restored = JsonSerializer.Deserialize<ThreadCatalogueTapDrillRecord[]>(JsonSerializer.Serialize(drills))!;
            Compare(JsonSerializer.SerializeToElement(restored.Select(ProjectDrill)), expected, key, differences);
        }
        else
            await Assert.That(refusal.Kind).IsEqualTo(ThreadCatalogueRefusalKindRecord.SymbolMismatch);

        expected = native.GetProperty("default");
        found = ThreadCatalogueOperations.TryGetDefaultDrill(name, out var selected, out refusal);
        await Assert.That(found).IsEqualTo(expected.ValueKind != JsonValueKind.Null);
        if (found)
        {
            var restored = JsonSerializer.Deserialize<ThreadCatalogueDefaultDrillRecord>(JsonSerializer.Serialize(selected));
            var projected = new { diameter_mm = restored.DiameterMillimetres, unit = Snake(restored.Unit),
                from_table = restored.Table is { } table ? Snake(table) : null };
            Compare(JsonSerializer.SerializeToElement(projected), expected, key + " default", differences);
        }
        else
            await Assert.That(refusal.Kind).IsEqualTo(ThreadCatalogueRefusalKindRecord.SymbolMismatch);
        await Assert.That(string.Join(Environment.NewLine, differences)).IsEqualTo(string.Empty);
    }

    private static object ProjectDrill(ThreadCatalogueTapDrillRecord drill) => new
    {
        diameter_mm = drill.DiameterMillimetres,
        from = drill.Published is { } table ? (object)new { type = "table", table = Snake(table.Table) }
            : new { type = drill.Source == ThreadTapDrillSourceRecord.PgRule ? "pg_rule" : "basic_minor" },
        drill = drill.Published is { } row ? ProjectTable(row) : null,
    };

    private static object ProjectTable(ThreadTableTapDrillRecord row) => new
    {
        @class = row.Class switch
        {
            ThreadTapDrillClassRecord.Classes1BAnd2B => "1b_and_2b",
            ThreadTapDrillClassRecord.Class3B => "3b",
            _ => "iso_2306",
        },
        diameter = row.Diameter, unit = Snake(row.Unit), diameter_mm = row.DiameterMillimetres, fraction = row.FractionalInchName,
        percent_of_thread = row.PercentOfThread, probable_oversize = row.ProbableOversizeInches, probable_hole = row.ProbableHoleInches,
        probable_hole_mm = row.ProbableHoleMillimetres, percent_at_probable_hole = row.PercentAtProbableHole,
        not_in_iso_r_235 = row.IsMarkedOutsideIsoR235,
        editions = row.Editions switch
        {
            ThreadTapDrillEditionsRecord.None => null,
            ThreadTapDrillEditionsRecord.Handbook1969 => "only1969",
            ThreadTapDrillEditionsRecord.FederalStandard1991 => "only1991",
            _ => "both",
        },
        kept_as_printed = row.Corrections.Select(cell => new { quantity = Snake(cell.Quantity), printed = cell.Printed, rule = cell.Rule }),
    };
}
