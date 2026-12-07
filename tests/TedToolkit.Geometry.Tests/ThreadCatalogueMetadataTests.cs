using System.Text.Json;

namespace TedToolkit.Geometry.Tests;

internal sealed class ThreadCatalogueMetadataTests
{
    private const string Fixture = "thread_catalogue_metadata";
    private const string Override = "TEDTOOLKIT_THREAD_CATALOGUE_METADATA_REFERENCE";

    [Test]
    public async Task Should_match_the_order_form_and_capabilities_of_every_catalogue_item()
    {
        var items = ThreadCatalogue.GetItems();
        var native = await Read("items");
        await Assert.That(items.Length).IsEqualTo(30);
        await Assert.That(items.Length).IsEqualTo(native.GetArrayLength());
        for (var i = 0; i < items.Length; i++)
        {
            var item = items[i];
            var expected = native[i];
            var name = expected.GetProperty("name").GetString()!;
            await Assert.That(item.Item.ToString()).IsEqualTo(expected.GetProperty("id").GetString());
            await Assert.That(item.Name).IsEqualTo(name);
            await Assert.That(ThreadCatalogue.GetItem(item.Item)).IsEqualTo(item);
            await Assert.That(ThreadCatalogue.TryGetItem($"  {name.ToUpperInvariant()}  ", out var found)).IsTrue().Because(name);
            await Assert.That(found).IsEqualTo(item);
            await Assert.That(item.Group.ToString()).IsEqualTo(expected.GetProperty("group").GetString());
            await Assert.That(item.Family.ToString()).IsEqualTo(expected.GetProperty("family").GetString());
            await Assert.That(item.Unit.ToString()).IsEqualTo(expected.GetProperty("unit").GetString());
            await Assert.That(item.SeriesFamily?.ToString()).IsEqualTo(expected.GetProperty("seriesFamily").GetString());
            await Assert.That(item.SupportsOffListSizes).IsEqualTo(expected.GetProperty("offList").GetBoolean()).Because(name);
            await Assert.That(item.SupportsExternal).IsEqualTo(expected.GetProperty("external").GetBoolean()).Because(name);
            await Assert.That(item.SupportsInternal).IsEqualTo(expected.GetProperty("internal").GetBoolean()).Because(name);
            await Assert.That(item.CountsThreadsPerInch).IsEqualTo(expected.GetProperty("countsTpi").GetBoolean()).Because(name);
            await Assert.That(item.UsesIso4753Tip).IsEqualTo(expected.GetProperty("tip").GetString() == "Iso4753").Because(name);

            var form = item.Form;
            await Assert.That(form.Profile.ToString()).IsEqualTo(expected.GetProperty("profileId").GetString()).Because(name);
            await Assert.That(form.ProfileName).IsEqualTo(expected.GetProperty("profileName").GetString());
            await Assert.That(form.TaperOnDiameter).IsEqualTo(Number(expected.GetProperty("taper")));
            await Assert.That(form.IncludedAngleDegrees).IsEqualTo(Number(expected.GetProperty("included")));
            var flanks = expected.GetProperty("flanks");
            await Assert.That(form.Flanks.HasValue).IsEqualTo(flanks.ValueKind != JsonValueKind.Null);
            if (form.Flanks is { } angles)
                await SplineSpaceTests.Match([angles.FirstDegrees, angles.SecondDegrees], [flanks[0].GetDouble(), flanks[1].GetDouble()], name);
        }
        await Assert.That(ThreadCatalogue.TryGetItem("Not a catalogue thread", out _)).IsFalse();
    }

    [Test]
    public async Task Should_match_group_names_and_membership_in_catalogue_order()
    {
        var groups = await Read("groups");
        await Assert.That(groups.GetArrayLength()).IsEqualTo(Enum.GetValues<ThreadCatalogueGroup>().Length);
        for (var i = 0; i < groups.GetArrayLength(); i++)
        {
            var row = groups[i];
            var group = (ThreadCatalogueGroup)i;
            await Assert.That(group.ToString()).IsEqualTo(row.GetProperty("id").GetString());
            var name = row.GetProperty("name").GetString()!;
            await Assert.That(ThreadCatalogue.GetGroupName(group)).IsEqualTo(name);
            await Assert.That(ThreadCatalogue.TryGetGroup($"  {name.ToLowerInvariant()}", out var parsed)).IsTrue();
            await Assert.That(parsed).IsEqualTo(group);
            await MatchItems(ThreadCatalogue.GetItems(group), row.GetProperty("items"));
        }
        await Assert.That(ThreadCatalogue.TryGetGroup("Metric", out _)).IsFalse();
    }

    [Test]
    public async Task Should_match_standards_families_and_related_series_membership()
    {
        var families = await Read("families");
        await Assert.That(families.GetArrayLength()).IsEqualTo(Enum.GetValues<ThreadCatalogueFamily>().Length);
        for (var i = 0; i < families.GetArrayLength(); i++)
        {
            var row = families[i];
            var family = (ThreadCatalogueFamily)i;
            await Assert.That(family.ToString()).IsEqualTo(row.GetProperty("id").GetString());
            await Assert.That(ThreadCatalogue.GetFamilyName(family)).IsEqualTo(row.GetProperty("name").GetString());
            await MatchItems(ThreadCatalogue.GetItems(family), row.GetProperty("items"));
        }
        var related = await Read("related");
        await Assert.That(related.GetArrayLength()).IsEqualTo(Enum.GetValues<ThreadCatalogueSeriesFamily>().Length);
        foreach (var row in related.EnumerateArray())
        {
            var family = Enum.Parse<ThreadCatalogueSeriesFamily>(row.GetProperty("id").GetString()!);
            await MatchItems(ThreadCatalogue.GetItems(family), row.GetProperty("items"));
        }
    }

    private static async Task MatchItems(IEnumerable<ThreadCatalogueItemInfo> items, JsonElement native)
    {
        var values = native.EnumerateArray().Select(row => row.GetString());
        await Assert.That(items.Select(item => item.Item.ToString()).SequenceEqual(values)).IsTrue();
    }

    private static double? Number(JsonElement value) => value.ValueKind == JsonValueKind.Null ? null : value.GetDouble();
    private static async Task<JsonElement> Read(string key) => (await SolidCoreReference.ReadRecord(Fixture, Override, key)).Record;
}
