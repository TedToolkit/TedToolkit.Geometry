using System.Text.Json;

namespace TedToolkit.Geometry.Tests;

internal sealed class ThreadCatalogueNumericLookupTests
{
    private const string Fixture = "thread_catalogue_numeric_lookup";
    private const string Override = "TEDTOOLKIT_THREAD_CATALOGUE_NUMERIC_LOOKUP_REFERENCE";

    [Test]
    public async Task Should_match_the_largest_major_diameter_in_all_catalogue_items()
    {
        var maxima = await Read("maxima");
        await Assert.That(maxima.GetArrayLength()).IsEqualTo(ThreadCatalogue.GetItems().Length);
        foreach (var row in maxima.EnumerateArray())
        {
            var item = Enum.Parse<ThreadCatalogueItem>(row[0].GetString()!);
            var actual = ThreadCatalogue.GetLargestMajorDiameterMillimetres(item);
            await Assert.That(actual.HasValue).IsEqualTo(row[1].ValueKind != JsonValueKind.Null).Because(item.ToString());
            if (actual is { } major)
                await Assert.That(major).IsEqualTo(row[1].GetDouble()).Within(1e-12).Because(item.ToString());
        }
    }

    [Test]
    [Arguments("coarse-m8")]
    [Arguments("fine-m8")]
    [Arguments("fine-m8-length-as-tpi")]
    [Arguments("minor-float-slack")]
    [Arguments("over-slack")]
    [Arguments("unc-inches")]
    [Arguments("unc-tpi")]
    [Arguments("unc-outside-tpi")]
    [Arguments("unj-precise")]
    [Arguments("acme-inches")]
    [Arguments("pipe-major")]
    [Arguments("pipe-nominal")]
    [Arguments("g-tpi")]
    [Arguments("g-pitch")]
    [Arguments("rc-representative")]
    [Arguments("ba-pitch")]
    [Arguments("rd-pitch")]
    [Arguments("rd-rejected")]
    [Arguments("negative-diameter")]
    [Arguments("zero-pitch")]
    [Arguments("nan")]
    [Arguments("custom-empty")]
    public async Task Should_match_lookup_in_each_standard_unit_and_threads_per_inch(string key)
    {
        var row = await Read(key);
        var item = Enum.Parse<ThreadCatalogueItem>(row.GetProperty("item").GetString()!);
        var major = Number(row.GetProperty("major"));
        var pitch = Number(row.GetProperty("pitch"));
        var found = row.GetProperty("tpi").GetBoolean()
            ? ThreadCatalogue.TryFindByThreadsPerInch(item, major, pitch, out var entry)
            : ThreadCatalogue.TryFindByStandardDimensions(item, major, pitch, out entry);
        await Assert.That(found ? entry.Designation : null).IsEqualTo(row.GetProperty("result").GetString());
    }

    [Test]
    [Arguments("mm-metric-coarse")]
    [Arguments("mm-metric-fine")]
    [Arguments("mm-within")]
    [Arguments("mm-outside")]
    [Arguments("mm-unified")]
    [Arguments("mm-inch-pitch")]
    [Arguments("mm-npt")]
    [Arguments("mm-ba")]
    [Arguments("mm-invalid")]
    [Arguments("mm-empty")]
    public async Task Should_match_millimetre_size_queries_and_pitch_order(string key)
    {
        var row = await Read(key);
        var item = Enum.Parse<ThreadCatalogueItem>(row.GetProperty("item").GetString()!);
        var major = Number(row.GetProperty("major"));
        var pitch = Number(row.GetProperty("pitch"));
        var found = ThreadCatalogue.TryFindSizeMillimetres(item, major, pitch, out var entry);
        await Assert.That(found ? entry.Designation : null).IsEqualTo(row.GetProperty("match").GetString());
        var all = ThreadCatalogue.GetSizesAtMajorDiameterMillimetres(item, major);
        await Assert.That(all.Select(size => size.Designation).SequenceEqual(
            row.GetProperty("sizesAt").EnumerateArray().Select(value => value.GetString()))).IsTrue();
    }

    private static double Number(JsonElement value) => value.ValueKind == JsonValueKind.Null ? double.NaN : value.GetDouble();
    private static async Task<JsonElement> Read(string key) => (await SolidCoreReference.ReadRecord(Fixture, Override, key)).Record;
}
