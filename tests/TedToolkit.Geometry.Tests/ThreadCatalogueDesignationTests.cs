using System.Text.Json;

namespace TedToolkit.Geometry.Tests;

internal sealed class ThreadCatalogueDesignationTests
{
    private const string Fixture = "thread_catalogue_designations";
    private const string Override = "TEDTOOLKIT_THREAD_CATALOGUE_DESIGNATIONS_REFERENCE";

    [Test]
    public async Task Should_read_every_canonical_listed_designation_without_a_class_or_hand_suffix()
    {
        var native = await Read("canonical");
        await Assert.That(native.GetProperty("exceptions").GetArrayLength()).IsEqualTo(0);
        var entries = ThreadCatalogue.GetItems().SelectMany(item => ThreadCatalogue.GetEntries(item.Item)).ToArray();
        await Assert.That(entries.Length).IsEqualTo(native.GetProperty("count").GetInt32());
        foreach (var entry in entries)
        {
            var found = ThreadCatalogue.TryReadDesignation(entry.Designation, out var reading);
            await Assert.That(found).IsTrue().Because(entry.Designation);
            await Assert.That(reading).IsEqualTo(new ThreadDesignationReading(entry, IsListed: true, IsLeftHanded: false)).Because(entry.Designation);
        }
    }

    [Test]
    [Arguments("metric-listed")]
    [Arguments("metric-cased")]
    [Arguments("mj-listed")]
    [Arguments("unified-listed")]
    [Arguments("unified-cased")]
    [Arguments("unj-listed")]
    [Arguments("iso-taper-alias")]
    [Arguments("iso-parallel-alias")]
    [Arguments("iso-internal-taper")]
    [Arguments("iso-internal-parallel")]
    [Arguments("american-pipe-cased")]
    [Arguments("american-pipe-nominal")]
    [Arguments("pipe-excluded")]
    [Arguments("pg-cased")]
    [Arguments("knuckle-cased")]
    [Arguments("acme-cased")]
    [Arguments("square-listed")]
    [Arguments("acme-sanitary-excluded")]
    [Arguments("sti-marker")]
    [Arguments("sti-metric-marker")]
    [Arguments("metric-left")]
    [Arguments("acme-left")]
    [Arguments("trapezoidal-left")]
    [Arguments("zero-length")]
    [Arguments("wrong-symbol")]
    [Arguments("max-designation-length")]
    [Arguments("over-designation-length")]
    [Arguments("metric-class")]
    [Arguments("metric-invalid-class")]
    [Arguments("metric-repeat-class")]
    [Arguments("metric-special")]
    [Arguments("metric-no-coarse-pitch")]
    [Arguments("metric-multistart")]
    [Arguments("metric-invalid-lead")]
    [Arguments("unified-class")]
    [Arguments("unified-symbol-mismatch")]
    [Arguments("unified-special")]
    [Arguments("trapezoidal-special")]
    [Arguments("trapezoidal-multistart")]
    [Arguments("acme-class")]
    [Arguments("buttress-class")]
    [Arguments("iso-pipe-class")]
    [Arguments("custom")]
    [Arguments("custom-invalid")]
    public async Task Should_match_family_aliases_suffixes_and_refusals(string key)
    {
        var native = await Read(key);
        var input = native.GetProperty("text").GetString();
        var expected = native.GetProperty("read");
        var found = ThreadCatalogue.TryReadDesignation(input, out var reading);
        await Assert.That(found).IsEqualTo(expected.ValueKind != JsonValueKind.Null).Because(key);
        if (found)
            await MatchReading(reading, expected);
    }

    [Test]
    [Arguments("metric-class")]
    [Arguments("metric-invalid-class")]
    [Arguments("metric-repeat-class")]
    [Arguments("metric-special")]
    [Arguments("metric-multistart")]
    [Arguments("metric-invalid-lead")]
    [Arguments("unified-class")]
    [Arguments("unified-symbol-mismatch")]
    [Arguments("unified-special")]
    [Arguments("trapezoidal-multistart")]
    [Arguments("iso-pipe-class")]
    [Arguments("custom-invalid")]
    [Arguments("over-designation-length")]
    public async Task Should_match_the_strict_reader_and_its_refusal_details(string key)
    {
        var native = await Read(key);
        var expected = native.GetProperty("written");
        var kind = expected[0].GetString();
        var accepted = ThreadCatalogue.TryReadDesignationAsWritten(native.GetProperty("text").GetString(), out var reading, out var refusal);
        await Assert.That(accepted).IsEqualTo(kind == "Accepted").Because(key);
        if (accepted)
        {
            await MatchReading(reading, expected[1]);
            return;
        }

        await Assert.That(refusal.Kind.ToString()).IsEqualTo(kind);
        if (kind is "NotAClass" or "RepeatedClass")
            await Assert.That(refusal.WrittenClass).IsEqualTo(expected[1].GetString());
        if (kind == "SymbolMismatch")
        {
            await Assert.That(refusal.NamedItem?.ToString()).IsEqualTo(expected[1].GetString());
            await Assert.That(refusal.FoundThread?.Designation).IsEqualTo(expected[2].GetString());
        }
    }

    private static async Task MatchReading(ThreadDesignationReading reading, JsonElement expected)
    {
        await Assert.That(reading.Thread.Designation).IsEqualTo(expected.GetProperty("designation").GetString());
        await Assert.That(reading.Thread.Item.ToString()).IsEqualTo(expected.GetProperty("item").GetString());
        await Assert.That(reading.IsListed).IsEqualTo(expected.GetProperty("listed").GetBoolean());
        await Assert.That(reading.IsLeftHanded).IsEqualTo(expected.GetProperty("leftHand").GetBoolean());
        await Assert.That(reading.Starts).IsEqualTo(expected.GetProperty("starts").GetInt32());
        await Assert.That(reading.ClassName).IsEqualTo(expected.GetProperty("class").GetString());
    }

    private static async Task<JsonElement> Read(string key) => (await SolidCoreReference.ReadRecord(Fixture, Override, key)).Record;
}
