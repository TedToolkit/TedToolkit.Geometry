using System.Text.Json;

namespace TedToolkit.Geometry.Tests;

internal sealed class ThreadCatalogueFitTests
{
    private const string Fixture = "thread_catalogue_fit";
    private const string Override = "TEDTOOLKIT_THREAD_CATALOGUE_FIT_REFERENCE";

    [Test]
    public async Task Should_match_radial_spans_and_default_drills_through_the_size_range_of_each_item()
    {
        var groups = ThreadCatalogue.GetItems().Select(item => item.Item.ToString()).Append("BsptInternal");
        foreach (var group in groups)
        {
            foreach (var row in (await Read(group)).EnumerateArray())
            {
                var name = row[0].GetString()!;
                await MatchSpan(name, ThreadSide.External, row[1]);
                await MatchSpan(name, ThreadSide.Internal, row[2]);
                var hasDrill = ThreadCatalogue.TryGetDefaultTapDrill(name, out var drill);
                await Assert.That(hasDrill).IsEqualTo(row[3].ValueKind != JsonValueKind.Null).Because(name);
                if (hasDrill)
                    await Assert.That(drill).IsEqualTo(row[3].GetDouble()).Within(1e-10).Because(name);
            }
        }
    }

    [Test]
    [Arguments("metric-nominal")]
    [Arguments("metric-drill-only")]
    [Arguments("metric-coarse-drill")]
    [Arguments("metric-coarse-shaft")]
    [Arguments("metric-fine-first-pitch")]
    [Arguments("metric-nominal-within")]
    [Arguments("metric-nominal-outside")]
    [Arguments("metric-tie")]
    [Arguments("coarse-past-standard")]
    [Arguments("coarse-past-seventy")]
    [Arguments("coarse-hundred-shaft")]
    [Arguments("coarse-hundred-hole")]
    [Arguments("coarse-hundred-fifty")]
    [Arguments("coarse-upper-bound")]
    [Arguments("coarse-above-span")]
    [Arguments("coarse-below-span")]
    [Arguments("unified-shaft")]
    [Arguments("unified-drill")]
    [Arguments("unified-nearest")]
    [Arguments("unified-past-coarse")]
    [Arguments("taper-shaft")]
    [Arguments("taper-nominal-hole")]
    [Arguments("taper-nearest-hole")]
    [Arguments("parallel-pipe-hole")]
    [Arguments("npt-shaft")]
    [Arguments("npt-drill")]
    [Arguments("knuckle-shaft")]
    [Arguments("pg-drill")]
    [Arguments("trapezoidal-hole")]
    [Arguments("acme-hole")]
    [Arguments("sti-inch-shaft")]
    [Arguments("sti-inch-hole")]
    [Arguments("custom-shaft")]
    [Arguments("custom-hole")]
    [Arguments("zero-diameter")]
    [Arguments("negative-diameter")]
    [Arguments("nan-diameter")]
    [Arguments("infinite-diameter")]
    public async Task Should_pick_the_same_size_for_a_measured_shaft_or_hole(string key)
    {
        var native = await Read(key);
        var item = Enum.Parse<ThreadCatalogueItem>(native.GetProperty("item").GetString()!);
        var side = Enum.Parse<ThreadSide>(native.GetProperty("side").GetString()!);
        var rule = Enum.Parse<ThreadCatalogueFitRule>(native.GetProperty("rule").GetString()!);
        var diameter = Diameter(native);
        var found = ThreadCatalogue.TryFit(item, diameter, side, rule, out var thread);
        await Assert.That(found ? thread.Designation : null).IsEqualTo(native.GetProperty("result").GetString());
    }

    [Test]
    [Arguments("metric-at-major")]
    [Arguments("metric-border-shaft")]
    [Arguments("metric-outside-shaft")]
    [Arguments("metric-border-hole")]
    [Arguments("metric-outside-hole")]
    [Arguments("metric-hole-drill-near")]
    [Arguments("metric-mid-size")]
    [Arguments("metric-off-list-face")]
    [Arguments("off-list-unc")]
    [Arguments("npt-face")]
    [Arguments("custom-face")]
    [Arguments("custom-away")]
    [Arguments("thread-nan-face")]
    public async Task Should_match_the_face_fit_of_a_specific_thread(string key)
    {
        var native = await Read(key);
        var side = Enum.Parse<ThreadSide>(native.GetProperty("side").GetString()!);
        var actual = ThreadCatalogue.Fits(native.GetProperty("designation").GetString(), Diameter(native), side);
        await Assert.That(actual).IsEqualTo(native.GetProperty("result").GetBoolean());
    }

    private static async Task MatchSpan(string? name, ThreadSide side, JsonElement expected)
    {
        var found = ThreadCatalogue.TryGetSpan(name, side, out var span);
        await Assert.That(found).IsEqualTo(expected.ValueKind != JsonValueKind.Null).Because($"{name} {side}");
        if (found)
            await SplineSpaceTests.Match([span.Inner, span.Outer], [expected[0].GetDouble(), expected[1].GetDouble()], $"{name} {side}");
    }

    private static double Diameter(JsonElement row)
    {
        var number = row.GetProperty("diameter");
        return number.ValueKind == JsonValueKind.Null ? double.NaN : number.GetDouble();
    }

    private static async Task<JsonElement> Read(string key) => (await SolidCoreReference.ReadRecord(Fixture, Override, key)).Record;
}
