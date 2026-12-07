using System.Text.Json;

namespace TedToolkit.Geometry.Tests;

internal sealed class MetricThreadCatalogueTests
{
    private const string Fixture = "metric_thread_catalogue";
    private const string Override = "TEDTOOLKIT_METRIC_THREAD_CATALOGUE_REFERENCE";

    [Test]
    [Arguments(MetricThreadSeries.Coarse)]
    [Arguments(MetricThreadSeries.Fine)]
    [Arguments(MetricThreadSeries.MjFastener)]
    [Arguments(MetricThreadSeries.MjScrew)]
    public async Task Should_match_every_listed_size_in_the_native_series_order(MetricThreadSeries series)
    {
        var native = await Read(series.ToString());
        var sizes = MetricThreadCatalogue.GetSizes(series);
        var expected = native.GetProperty("sizes");
        var name = native.GetProperty("name").GetString()!;
        var form = ReadForm(native);
        await Assert.That(MetricThreadCatalogue.GetSeriesName(series)).IsEqualTo(name);
        var noisyName = $" {name.ToUpperInvariant().Replace(" ", "\t ", StringComparison.Ordinal)} ";
        await Assert.That(MetricThreadCatalogue.TryParseSeries(noisyName, out var parsedSeries)).IsTrue();
        await Assert.That(parsedSeries).IsEqualTo(series);
        await Assert.That(sizes.Length).IsEqualTo(expected.GetArrayLength());
        for (var i = 0; i < sizes.Length; i++)
        {
            var actual = sizes[i];
            await MatchSize(actual, expected[i], series);
            await Assert.That(actual.Form).IsEqualTo(form);
            await Assert.That(MetricThreadCatalogue.TryFind(series, actual.MajorDiameter, actual.Pitch, out var found)).IsTrue();
            await Assert.That(found).IsEqualTo(actual);
        }
    }

    [Test]
    public async Task Should_match_the_total_native_catalogue_size()
    {
        var actual = Enum.GetValues<MetricThreadSeries>().Sum(series => MetricThreadCatalogue.GetSizes(series).Length);
        await Assert.That(actual).IsEqualTo((await Read("count-all")).GetInt32());
    }

    [Test]
    public async Task Should_match_the_native_acceptance_and_normalization_of_metric_designations()
    {
        foreach (var entry in (await Read("designations")).EnumerateArray())
        {
            var text = entry.GetProperty("text").GetString();
            var parsed = MetricThreadCatalogue.TryParseDesignation(text, out var size);
            await MatchFound(parsed, size, entry.GetProperty("found"), text ?? "null");
            if (parsed)
            {
                await Assert.That(MetricThreadCatalogue.TryParseDesignation(size.ToString(), out var roundTripped)).IsTrue();
                await Assert.That(roundTripped).IsEqualTo(size);
            }
        }
    }

    [Test]
    public async Task Should_match_list_lookup_by_form_and_series_at_numeric_boundaries()
    {
        var series = Enum.GetValues<MetricThreadSeries>();
        foreach (var entry in (await Read("nominals")).EnumerateArray())
        {
            var form = ReadForm(entry);
            var diameter = entry.GetProperty("diameter").GetDouble();
            var pitch = entry.GetProperty("pitch").GetDouble();
            var found = MetricThreadCatalogue.TryFind(form, diameter, pitch, out var size);
            await MatchFound(found, size, entry.GetProperty("found"), $"{form} {diameter:R} x {pitch:R}");
            var expectedSeries = entry.GetProperty("series");
            for (var i = 0; i < series.Length; i++)
            {
                found = MetricThreadCatalogue.TryFind(series[i], diameter, pitch, out size);
                await MatchFound(found, size, expectedSeries[i], $"{series[i]} {diameter:R} x {pitch:R}");
            }
        }
    }

    [Test]
    [Arguments("M1x0.2")]
    [Arguments("M1")]
    [Arguments("M8")]
    [Arguments("M10x1")]
    [Arguments("M36x1.5")]
    [Arguments("M125x8")]
    [Arguments("MJ5x0.8")]
    [Arguments("MJ6x1")]
    [Arguments("MJ17x1")]
    [Arguments("MJ20x2.5")]
    public async Task Should_match_applicable_classes_and_geometry_of_selected_listed_sizes(string designation)
    {
        var native = await Read(designation);
        await Assert.That(MetricThreadCatalogue.TryParseDesignation(designation, out var size)).IsTrue();
        var expectedClasses = native.GetProperty("classes").EnumerateArray().Select(entry => entry.GetString()).ToArray();
        var classes = size.GetAvailableClasses();
        await Assert.That(classes.Select(toleranceClass => toleranceClass.ToString()).SequenceEqual(expectedClasses)).IsTrue();
        var basic = size.GetBasicDimensions();
        await SplineSpaceTests.Match([basic.MajorDiameter, basic.Pitch, basic.PitchDiameter, basic.InternalMinorDiameter, basic.ExternalMinorDiameter],
            native.GetProperty("basic").EnumerateArray().Select(entry => entry.GetDouble()).ToArray(), designation);
        var nativeRadii = native.GetProperty("radii");
        (double Minimum, double Maximum)? radii = nativeRadii.ValueKind == JsonValueKind.Null ? null : (nativeRadii[0].GetDouble(), nativeRadii[1].GetDouble());
        await Assert.That(basic.ExternalRootRadii).IsEqualTo(radii);
    }

    private static async Task MatchFound(bool found, MetricThreadSize size, JsonElement native, string note)
    {
        await Assert.That(found).IsEqualTo(native.ValueKind != JsonValueKind.Null).Because(note);
        if (found)
        {
            var series = Enum.Parse<MetricThreadSeries>(native.GetProperty("series").GetString()!);
            await MatchSize(size, native.GetProperty("size"), series);
        }
    }

    private static async Task MatchSize(MetricThreadSize size, JsonElement expected, MetricThreadSeries series)
    {
        await Assert.That(size.Series).IsEqualTo(series);
        await Assert.That(size.DiameterHundredths).IsEqualTo(expected[0].GetInt32());
        await Assert.That(size.PitchHundredths).IsEqualTo(expected[1].GetInt32());
        await Assert.That(size.ToString()).IsEqualTo(expected[2].GetString());
    }

    private static MetricThreadForm ReadForm(JsonElement element) => element.GetProperty("form").GetString() == "M" ? MetricThreadForm.M : MetricThreadForm.Mj;

    private static async Task<JsonElement> Read(string key) => (await SolidCoreReference.ReadRecord(Fixture, Override, key)).Record;
}
