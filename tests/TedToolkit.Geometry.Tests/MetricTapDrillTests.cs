using System.Text.Json;

namespace TedToolkit.Geometry.Tests;

internal sealed class MetricTapDrillTests
{
    private const string Fixture = "metric_tap_drills";
    private const string Override = "TEDTOOLKIT_METRIC_TAP_DRILLS_REFERENCE";

    [Test]
    [Arguments("iso-coarse-table", 37)]
    [Arguments("iso-fine-table", 91)]
    public async Task Should_match_all_native_iso_2306_metric_table_drills(string key, int count)
    {
        var rows = await Read(key);
        await Assert.That(rows.GetArrayLength()).IsEqualTo(count);
        foreach (var row in rows.EnumerateArray())
        {
            var diameter = row.GetProperty("diameter").GetDouble();
            var pitch = row.GetProperty("pitch").GetDouble();
            var drill = MetricThreadGeometry.GetDefaultTapDrill(MetricThreadForm.M, diameter, pitch);
            await Assert.That(drill.Diameter).IsEqualTo(row.GetProperty("drill").GetDouble()).Because($"{diameter:R} x {pitch:R}");
            await Assert.That(drill.Source).IsEqualTo(Source(row, MetricThreadTapDrillSource.IsoRule));
        }
    }

    [Test]
    [Arguments("m-unlisted", MetricThreadTapDrillSource.IsoRule)]
    [Arguments("m-unlisted-sub-hundredth", MetricThreadTapDrillSource.BasicMinorDiameter)]
    [Arguments("m-fine-small", MetricThreadTapDrillSource.IsoRule)]
    [Arguments("m-coarse-outside", MetricThreadTapDrillSource.IsoRule)]
    [Arguments("m-fine-outside", MetricThreadTapDrillSource.IsoRule)]
    [Arguments("mj-default", MetricThreadTapDrillSource.BasicMinorDiameter)]
    [Arguments("mj-unlisted", MetricThreadTapDrillSource.BasicMinorDiameter)]
    public async Task Should_match_default_drill_selection_and_ranges_outside_the_tables(string key, MetricThreadTapDrillSource fallback)
    {
        var row = await Read(key);
        var (form, diameter, pitch) = Dimensions(row);
        var drill = MetricThreadGeometry.GetDefaultTapDrill(form, diameter, pitch);
        await Assert.That(drill.Diameter).IsEqualTo(row.GetProperty("drill").GetDouble());
        await Assert.That(drill.Source).IsEqualTo(Source(row, fallback));
        await MatchRange(MetricThreadGeometry.GetTapDrillRange(form, diameter, pitch), row);
    }

    [Test]
    [Arguments("m-internal-range")]
    [Arguments("m-special-class-range")]
    [Arguments("m-unlisted-internal-range")]
    [Arguments("mj-small-range")]
    [Arguments("mj-large-range")]
    public async Task Should_use_the_native_internal_minor_diameter_limits_when_a_class_is_given(string key)
    {
        var row = await Read(key);
        var (form, diameter, pitch) = Dimensions(row);
        await Assert.That(MetricThreadToleranceClass.TryParse(row.GetProperty("class").GetString().AsSpan(), out var toleranceClass)).IsTrue();
        await MatchRange(MetricThreadGeometry.GetTapDrillRange(form, diameter, pitch, toleranceClass), row);
    }

    [Test]
    public async Task Should_match_iso_rule_rounding_and_reject_off_grid_dimensions()
    {
        foreach (var row in (await Read("iso-formula")).EnumerateArray())
        {
            var diameter = row.GetProperty("diameter").GetDouble();
            var pitch = row.GetProperty("pitch").GetDouble();
            await MatchCalculated(row.GetProperty("result"), () => MetricThreadGeometry.GetIsoTapDrillDiameter(diameter, pitch));
        }
    }

    [Test]
    public async Task Should_match_the_native_60_degree_thread_percentage_and_its_geometric_bounds()
    {
        foreach (var row in (await Read("percent")).EnumerateArray())
        {
            var diameter = row.GetProperty("diameter").GetDouble();
            var hole = row.GetProperty("hole").GetDouble();
            var pitch = row.GetProperty("pitch").GetDouble();
            await MatchCalculated(row.GetProperty("result"), () => MetricThreadGeometry.GetThreadPercentage(diameter, hole, pitch));
        }
    }

    private static async Task MatchCalculated(JsonElement result, Func<double> calculate)
    {
        if (result.TryGetProperty("value", out var value))
        {
            await Assert.That(calculate()).IsEqualTo(value.GetDouble()).Within(1e-12);
            return;
        }
        var parameter = result.GetProperty("parameter").GetString();
        if (parameter is null)
        {
            await Assert.That(() => _ = calculate()).Throws<ArgumentException>();
            return;
        }
        var failure = await Assert.That(() => _ = calculate()).Throws<ArgumentOutOfRangeException>();
        var expected = parameter switch { "diameter" or "major diameter" => "majorDiameter", "hole" => "holeDiameter", _ => parameter };
        await Assert.That(failure!.ParamName).IsEqualTo(expected);
    }

    private static (MetricThreadForm Form, double Diameter, double Pitch) Dimensions(JsonElement row) =>
        (row.GetProperty("form").GetString() == "M" ? MetricThreadForm.M : MetricThreadForm.Mj,
            row.GetProperty("diameter").GetDouble(), row.GetProperty("pitch").GetDouble());

    private static MetricThreadTapDrillSource Source(JsonElement row, MetricThreadTapDrillSource fallback) =>
        row.GetProperty("table").GetString() switch
        {
            "metric_coarse" => MetricThreadTapDrillSource.IsoCoarseTable,
            "metric_fine" => MetricThreadTapDrillSource.IsoFineTable,
            null => fallback,
            var value => throw new InvalidOperationException(value),
        };

    private static async Task MatchRange((double Minimum, double Maximum) actual, JsonElement row)
    {
        var range = row.GetProperty("range");
        await Assert.That(actual.Minimum).IsEqualTo(range[0].GetDouble()).Within(1e-12);
        await Assert.That(actual.Maximum).IsEqualTo(range[1].GetDouble()).Within(1e-12);
    }

    private static async Task<JsonElement> Read(string key) => (await SolidCoreReference.ReadRecord(Fixture, Override, key)).Record;
}
