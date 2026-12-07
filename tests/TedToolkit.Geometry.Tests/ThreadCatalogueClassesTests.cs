using System.Globalization;
using System.Text.Json;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class ThreadCatalogueClassesTests
{
    private const string Fixture = "thread_catalogue_classes";
    private const string Override = "TEDTOOLKIT_THREAD_CATALOGUE_CLASSES_REFERENCE";

    [Test]
    public async Task Should_list_every_catalogue_size_class_in_family_order()
    {
        var discrepancies = new List<string>();
        var count = 0;
        foreach (var item in ThreadCatalogue.GetItems())
        {
            var rows = (await Read(item.Item.ToString())).GetProperty("classes");
            foreach (var row in rows.EnumerateArray())
                CompareClasses(row[0].GetString()!, row[1].EnumerateArray().Select(ParseClass), discrepancies);
            count += rows.GetArrayLength();
        }
        await Assert.That(count).IsEqualTo(2176);
        await Assert.That(string.Join(Environment.NewLine, discrepancies.Take(30))).IsEqualTo(string.Empty);
    }

    [Test]
    public async Task Should_match_standard_and_written_limits_and_taper_refusals()
    {
        var discrepancies = new List<string>();
        foreach (var item in ThreadCatalogue.GetItems())
        {
            var rows = (await Read(item.Item.ToString())).GetProperty("limits");
            foreach (var row in rows.EnumerateArray())
                CompareClassLimits(row, discrepancies);
        }
        foreach (var row in (await Read("BsptInternal")).EnumerateArray())
            CompareClassLimits(row, discrepancies);
        await Assert.That(string.Join(Environment.NewLine, discrepancies.Take(30))).IsEqualTo(string.Empty);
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
    [Arguments("custom-special")]
    public async Task Should_match_published_class_availability_on_off_list_sizes(string key)
    {
        var row = await Read(key);
        var discrepancies = new List<string>();
        CompareClasses(row[0].GetString()!, row[1].EnumerateArray().Select(c => ParseClass(c[0])), discrepancies);
        CompareClassLimits(row, discrepancies);
        await Assert.That(string.Join(Environment.NewLine, discrepancies.Take(30))).IsEqualTo(string.Empty);
    }

    [Test]
    public async Task Should_accept_an_applicable_nonrecommended_iso_class_and_refuse_the_other_side()
    {
        var discrepancies = new List<string>();
        var toleranceClass = new ThreadCatalogueClass("5H6H", ThreadSide.Internal);
        var expected = await Read("nonrecommended-metric");
        CompareClassLimits("M8", toleranceClass, expected, discrepancies);
        await Assert.That(string.Join(Environment.NewLine, discrepancies)).IsEqualTo(string.Empty);
        await Assert.That(ThreadCatalogue.TryGetClassLimits("M8", toleranceClass with { Side = ThreadSide.External }, out _)).IsFalse();
        await Assert.That(ThreadCatalogue.TryGetClasses("no thread", out _)).IsFalse();
        var requested = new ThreadClassRecord("5H6H", ThreadSideRecord.External);
        var found = ThreadCatalogueOperations.TryGetClassLimits("M8", requested, out _, out var refusal);
        await Assert.That(found).IsFalse();
        await Assert.That(refusal.Kind).IsEqualTo(ThreadCatalogueRefusalKindRecord.ClassNotOffered);
        await Assert.That(refusal.RequestedClass).IsEqualTo(requested);
    }

    private static void CompareClasses(string designation, IEnumerable<ThreadCatalogueClass> expected, List<string> discrepancies)
    {
        var found = ThreadCatalogue.TryGetClasses(designation, out var actual);
        if (!found || !actual.SequenceEqual(expected))
            discrepancies.Add($"{designation}: expected [{string.Join(", ", expected)}], got [{string.Join(", ", actual)}].");
    }

    private static void CompareClassLimits(JsonElement row, List<string> discrepancies)
    {
        var designation = row[0].GetString()!;
        foreach (var c in row[1].EnumerateArray())
            CompareClassLimits(designation, ParseClass(c[0]), c[1], discrepancies);
    }

    private static void CompareClassLimits(string designation, ThreadCatalogueClass toleranceClass, JsonElement expected, List<string> discrepancies)
    {
        var found = ThreadCatalogue.TryGetClassLimits(designation, toleranceClass, out var actual);
        var description = $"{designation}, {toleranceClass.Name} {toleranceClass.Side}";
        var requested = new ThreadClassRecord(toleranceClass.Name, (ThreadSideRecord)toleranceClass.Side);
        var foundRecord = ThreadCatalogueOperations.TryGetClassLimits(designation, requested, out var record, out var refusal);
        if (foundRecord != found)
            discrepancies.Add($"{description}: portable and kernel class resolution differ.");
        if (found != (expected.ValueKind != JsonValueKind.Null))
        {
            discrepancies.Add($"{description}: expected {(found ? "refusal" : "limits")}.");
            return;
        }
        if (!found)
        {
            if (refusal.Kind != ThreadCatalogueRefusalKindRecord.Invalid)
                discrepancies.Add($"{description}: expected a gauge-only refusal.");
            return;
        }
        if (actual.Unit.ToString() != expected[0].GetString())
            discrepancies.Add($"{description}: expected unit {expected[0].GetString()}, got {actual.Unit}.");
        CompareBounds(actual.Limits, expected[1], $"{description} ({actual.Unit})", discrepancies);
        CompareBounds(actual.LimitsMillimetres, expected[2], $"{description} (written millimetres)", discrepancies);
        var source = actual.Provenance switch
        {
            ThreadLimitProvenance.HandbookTable => "the handbook's table",
            ThreadLimitProvenance.HandbookConstruction => "the handbook's construction",
            ThreadLimitProvenance.SpecificationTable => "the specification's table",
            ThreadLimitProvenance.SpecificationConstruction => "the specification's construction",
            ThreadLimitProvenance.Table => "table",
            ThreadLimitProvenance.Formula => "formula",
            ThreadLimitProvenance.Standard => "standard",
            ThreadLimitProvenance.TwoPublishers => "two publishers: pitch diameter tolerance",
            ThreadLimitProvenance.ReferencePage => "reference page: pitch diameter tolerance",
            _ => null,
        };
        if (expected[3].GetString() != source)
            discrepancies.Add($"{description}: expected source {expected[3]}, got {source}.");
        if (foundRecord)
        {
            var restored = JsonSerializer.Deserialize<ThreadClassLimitsRecord>(JsonSerializer.Serialize(record));
            if (restored.Class != requested || restored.Unit.ToString() != expected[0].GetString() ||
                (ThreadLimitProvenance?)restored.Provenance != actual.Provenance)
                discrepancies.Add($"{description}: class identity, unit or provenance changed through the portable record.");
            CompareBounds(FromRecord(restored.Limits), expected[1], $"{description} (portable {restored.Unit})", discrepancies);
            CompareBounds(FromRecord(restored.LimitsMillimetres), expected[2], $"{description} (portable written millimetres)", discrepancies);
        }
    }

    private static ThreadSizeLimits FromRecord(ThreadSizeLimitsRecord limits) =>
        new(new(limits.Major.Minimum, limits.Major.Maximum), new(limits.Pitch.Minimum, limits.Pitch.Maximum), new(limits.Minor.Minimum, limits.Minor.Maximum));

    private static void CompareBounds(ThreadSizeLimits limits, JsonElement expected, string description, List<string> discrepancies)
    {
        double?[] bounds = [limits.Major.Maximum, limits.Major.Minimum, limits.Pitch.Maximum, limits.Pitch.Minimum, limits.Minor.Maximum, limits.Minor.Minimum];
        for (var i = 0; i < bounds.Length; i++)
        {
            var target = expected[i].ValueKind == JsonValueKind.Null ? (double?)null : expected[i].GetDouble();
            if (bounds[i].HasValue != target.HasValue || (target is { } value && bounds[i] is { } actual && Math.Abs(actual - value) > 1e-10))
                discrepancies.Add($"{description}, bound {i}: expected {target?.ToString(CultureInfo.InvariantCulture)}, got {bounds[i]?.ToString(CultureInfo.InvariantCulture)}.");
        }
    }

    private static ThreadCatalogueClass ParseClass(JsonElement row) => new(row[0].GetString()!, Enum.Parse<ThreadSide>(row[1].GetString()!));
    private static async Task<JsonElement> Read(string key) => (await SolidCoreReference.ReadRecord(Fixture, Override, key)).Record;
}
