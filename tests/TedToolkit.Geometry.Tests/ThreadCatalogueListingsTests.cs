using System.Text.Json;

namespace TedToolkit.Geometry.Tests;

internal sealed class ThreadCatalogueListingsTests
{
    private const string Fixture = "thread_catalogue_listings";
    private const string Override = "TEDTOOLKIT_THREAD_CATALOGUE_LISTINGS_REFERENCE";

    [Test]
    public async Task Should_match_every_listed_geometry_designation_and_its_side_in_catalogue_order()
    {
        var count = 0;
        foreach (var item in ThreadCatalogue.GetItems())
        {
            var key = item.Item.ToString();
            var rows = await Read(key);
            var entries = ThreadCatalogue.GetEntries(item.Item);
            await Assert.That(entries.Length).IsEqualTo(rows.GetArrayLength()).Because(key);
            for (var i = 0; i < entries.Length; i++)
                await MatchEntry(entries[i], rows[i], item.Item);
            var external = ThreadCatalogue.GetEntries(item.Item, ThreadSide.External);
            await Assert.That(external.Select(entry => entry.Designation).SequenceEqual(
                rows.EnumerateArray().Where(row => row[3].GetBoolean()).Select(row => row[0].GetString()))).IsTrue().Because(key);
            if (item.Item != ThreadCatalogueItem.BsptR)
            {
                var internalEntries = ThreadCatalogue.GetEntries(item.Item, ThreadSide.Internal);
                await Assert.That(internalEntries.Select(entry => entry.Designation).SequenceEqual(
                    rows.EnumerateArray().Where(row => row[4].GetBoolean()).Select(row => row[0].GetString()))).IsTrue().Because(key);
            }
            count += entries.Length;
        }
        await Assert.That(count).IsEqualTo(2176);
    }

    [Test]
    public async Task Should_return_rc_and_rp_mates_in_nominal_size_order_on_the_internal_side()
    {
        var expected = await Read("BsptInternal");
        var entries = ThreadCatalogue.GetEntries(ThreadCatalogueItem.BsptR, ThreadSide.Internal);
        await Assert.That(entries.Length).IsEqualTo(30);
        await Assert.That(entries.Length).IsEqualTo(expected.GetArrayLength());
        for (var i = 0; i < entries.Length; i++)
        {
            await MatchEntry(entries[i], expected[i], ThreadCatalogueItem.BsptR);
            await Assert.That(entries[i].Designation.StartsWith(i % 2 == 0 ? "Rc " : "Rp ", StringComparison.Ordinal)).IsTrue();
        }
    }

    private static async Task MatchEntry(ThreadCatalogueEntry entry, JsonElement native, ThreadCatalogueItem item)
    {
        var name = native[0].GetString();
        await Assert.That(entry.Designation).IsEqualTo(name).Because(item.ToString());
        await Assert.That(entry.Item).IsEqualTo(item);
        await SplineSpaceTests.Match([entry.MajorDiameterMillimetres, entry.PitchMillimetres], [native[1].GetDouble(), native[2].GetDouble()], entry.Designation);
        await Assert.That(entry.SupportsExternal).IsEqualTo(native[3].GetBoolean()).Because(entry.Designation);
        await Assert.That(entry.SupportsInternal).IsEqualTo(native[4].GetBoolean()).Because(entry.Designation);
    }

    private static async Task<JsonElement> Read(string key) => (await SolidCoreReference.ReadRecord(Fixture, Override, key)).Record;
}
