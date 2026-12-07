using System.Text.Json;

namespace TedToolkit.Geometry.Tests;

internal sealed class ThreadCatalogueWriteTests
{
    private const string Fixture = "thread_catalogue_write";
    private const string Override = "TEDTOOLKIT_THREAD_CATALOGUE_WRITE_REFERENCE";

    [Test]
    [Arguments("coarse-listed")]
    [Arguments("fine-listed")]
    [Arguments("coarse-fine-pitch")]
    [Arguments("metric-off-list")]
    [Arguments("metric-six-decimals")]
    [Arguments("metric-within-nanometres")]
    [Arguments("metric-not-nanometres")]
    [Arguments("metric-missing-root")]
    [Arguments("metric-diameter-too-big")]
    [Arguments("metric-zero-diameter")]
    [Arguments("metric-nan-pitch")]
    [Arguments("metric-coarse-pitch-invalid")]
    [Arguments("mj-off-list")]
    [Arguments("trapezoidal-off-list")]
    [Arguments("trapezoidal-pitch-off-plan")]
    [Arguments("buttress-metric")]
    [Arguments("unc-listed")]
    [Arguments("unc-unavailable")]
    [Arguments("uns-off-list")]
    [Arguments("uns-cross-series")]
    [Arguments("acme-decimal-spelling")]
    [Arguments("acme-mixed-fraction")]
    [Arguments("acme-inch-grid-reject")]
    [Arguments("stub-pitch-grid-reject")]
    [Arguments("buttress-decimal-spelling")]
    [Arguments("buttress-fraction")]
    [Arguments("npt-listed")]
    [Arguments("iso-taper-listed")]
    [Arguments("custom-no-size")]
    public async Task Should_match_the_written_size_and_the_designation_it_reads_back_as(string key)
    {
        var native = await Read(key);
        var item = Enum.Parse<ThreadCatalogueItem>(native.GetProperty("item").GetString()!);
        var major = Number(native.GetProperty("major"));
        var pitch = Number(native.GetProperty("pitch"));
        var found = ThreadCatalogue.TryFormatSize(item, major, pitch, out var written);
        await Assert.That(found ? written : null).IsEqualTo(native.GetProperty("written").GetString());
        if (found)
        {
            var read = ThreadCatalogue.TryReadDesignation(written, out var reading);
            await Assert.That(read ? reading.Thread.Designation : null).IsEqualTo(native.GetProperty("read").GetString());
        }
    }

    [Test]
    [Arguments("metric-class")]
    [Arguments("metric-alias")]
    [Arguments("unified-class")]
    [Arguments("typed-case-normalization")]
    [Arguments("pipe-mate")]
    [Arguments("source-hand")]
    [Arguments("strict-class-reject")]
    [Arguments("strict-symbol-reject")]
    [Arguments("strict-repeated-reject")]
    [Arguments("class-kept-verbatim")]
    [Arguments("empty-class")]
    [Arguments("max-class-bytes")]
    [Arguments("over-class-bytes")]
    [Arguments("unicode-class-over-limit")]
    [Arguments("decimal-read-acme")]
    [Arguments("decimal-read-buttress")]
    public async Task Should_match_the_canonical_callout_with_a_supplied_class_and_hand(string key)
    {
        var native = await Read(key);
        var name = native.GetProperty("designation").GetString();
        var toleranceClass = native.GetProperty("class").GetString();
        var leftHand = native.GetProperty("leftHand").GetBoolean();
        var found = ThreadCatalogue.TryFormatDesignation(name, toleranceClass, leftHand, out var written);
        await Assert.That(found ? written : null).IsEqualTo(native.GetProperty("written").GetString());
    }

    private static double Number(JsonElement value) => value.ValueKind == JsonValueKind.Null ? double.NaN : value.GetDouble();
    private static async Task<JsonElement> Read(string key) => (await SolidCoreReference.ReadRecord(Fixture, Override, key)).Record;
}
