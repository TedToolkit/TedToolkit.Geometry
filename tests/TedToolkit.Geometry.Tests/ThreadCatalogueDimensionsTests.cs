using System.Text.Json;

namespace TedToolkit.Geometry.Tests;

internal sealed class ThreadCatalogueDimensionsTests
{
    private const string Fixture = "thread_catalogue_dimensions";
    private const string Override = "TEDTOOLKIT_THREAD_CATALOGUE_DIMENSIONS_REFERENCE";

    [Test]
    public async Task Should_match_the_optional_dimensions_of_every_listed_size_in_both_units()
    {
        var differences = new List<string>();
        var count = 0;
        foreach (var item in ThreadCatalogue.GetItems())
        {
            var rows = await Read(item.Item.ToString());
            foreach (var row in rows.EnumerateArray())
                CompareRow(row[0].GetString(), row, differences);
            count += rows.GetArrayLength();
        }
        await Assert.That(count).IsEqualTo(2176);
        await Assert.That(string.Join(Environment.NewLine, differences.Take(20))).IsEqualTo(string.Empty);
    }

    [Test]
    public async Task Should_match_the_internal_iso_pipe_mates_at_the_gauge_plane()
    {
        var rows = await Read("BsptInternal");
        var differences = new List<string>();
        foreach (var row in rows.EnumerateArray())
            CompareRow(row[0].GetString(), row, differences);
        await Assert.That(rows.GetArrayLength()).IsEqualTo(30);
        await Assert.That(string.Join(Environment.NewLine, differences)).IsEqualTo(string.Empty);
    }

    [Test]
    [Arguments("metric-special")]
    [Arguments("mj-special")]
    [Arguments("unified-special")]
    [Arguments("trapezoidal-special")]
    [Arguments("buttress-metric-special")]
    [Arguments("buttress-inch-special")]
    [Arguments("acme-special")]
    [Arguments("stub-acme-special")]
    [Arguments("custom")]
    [Arguments("custom-trapezoidal")]
    public async Task Should_match_the_calculated_dimensions_of_off_list_callouts(string key)
    {
        var expected = await Read(key);
        var input = expected.GetProperty("text").GetString();
        var row = expected.GetProperty("dimensions");
        if (row.ValueKind == JsonValueKind.Null)
        {
            await Assert.That(ThreadCatalogue.TryGetBasicDimensions(input, out _)).IsFalse().Because(key);
            return;
        }
        var differences = new List<string>();
        CompareRow(input, row, differences);
        await Assert.That(string.Join(Environment.NewLine, differences)).IsEqualTo(string.Empty);
    }

    private static void CompareRow(string? input, JsonElement row, List<string> differences)
    {
        if (!ThreadCatalogue.TryGetBasicDimensions(input, out var dimensions))
        {
            differences.Add($"{input} could not be read.");
            return;
        }
        if (dimensions.Unit.ToString() != row[1].GetString())
            differences.Add($"{input} used {dimensions.Unit} instead of {row[1].GetString()}.");
        CompareNumbers(input, dimensions, row[2], row[3], differences);
        CompareNumbers(input, dimensions.ToMillimetres(), row[4], row[5], differences);
    }

    private static void CompareNumbers(string? input, ThreadCatalogueBasicDimensions dimensions, JsonElement basic, JsonElement optional, List<string> differences)
    {
        Compare(input, dimensions.Unit, nameof(dimensions.MajorDiameter), dimensions.MajorDiameter, basic[0], differences);
        Compare(input, dimensions.Unit, nameof(dimensions.Pitch), dimensions.Pitch, basic[1], differences);
        Compare(input, dimensions.Unit, nameof(dimensions.ThreadsPerInch), dimensions.ThreadsPerInch, optional[0], differences);
        Compare(input, dimensions.Unit, nameof(dimensions.PitchDiameter), dimensions.PitchDiameter, optional[1], differences);
        Compare(input, dimensions.Unit, nameof(dimensions.InternalMinorDiameter), dimensions.InternalMinorDiameter, optional[2], differences);
        Compare(input, dimensions.Unit, nameof(dimensions.ExternalMinorDiameter), dimensions.ExternalMinorDiameter, optional[3], differences);
        Compare(input, dimensions.Unit, nameof(dimensions.InternalMajorDiameter), dimensions.InternalMajorDiameter, optional[4], differences);
        Compare(input, dimensions.Unit, nameof(dimensions.ThreadHeight), dimensions.ThreadHeight, optional[5], differences);
        Compare(input, dimensions.Unit, nameof(dimensions.CrestClearance), dimensions.CrestClearance, optional[6], differences);
        Compare(input, dimensions.Unit, "Minimum external root radius", dimensions.ExternalRootRadii?.Minimum, optional[7], differences);
        Compare(input, dimensions.Unit, "Maximum external root radius", dimensions.ExternalRootRadii?.Maximum, optional[8], differences);
        Compare(input, dimensions.Unit, nameof(dimensions.CrestAndRootRadius), dimensions.CrestAndRootRadius, optional[9], differences);
        Compare(input, dimensions.Unit, nameof(dimensions.PitchDiameterAtSmallEnd), dimensions.PitchDiameterAtSmallEnd, optional[10], differences);
        Compare(input, dimensions.Unit, nameof(dimensions.EffectiveThreadLength), dimensions.EffectiveThreadLength, optional[11], differences);
    }

    private static void Compare(string? input, ThreadCatalogueUnit unit, string name, double? actual, JsonElement element, List<string> differences)
    {
        var expected = element.ValueKind == JsonValueKind.Null ? (double?)null : element.GetDouble();
        if (expected.HasValue != actual.HasValue || (expected is { } target && actual is { } number &&
            !(Math.Abs(number - target) <= Math.Max(1, Math.Abs(target)) * 1e-10)))
            differences.Add($"{input} {unit} {name}: expected {expected}, found {actual}.");
    }

    private static async Task<JsonElement> Read(string key) => (await SolidCoreReference.ReadRecord(Fixture, Override, key)).Record;
}
