using System.Text.Json;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class ThreadCatalogueRecordTests
{
    private const string Fixture = "thread_catalogue_record";
    private const string Override = "TEDTOOLKIT_THREAD_CATALOGUE_RECORD_REFERENCE";

    [Test]
    public async Task Should_match_the_portable_metadata_for_all_items()
    {
        var native = await Read("items");
        var items = ThreadCatalogueOperations.GetItems();
        await Assert.That(items.Length).IsEqualTo(30);
        await Assert.That(items.Length).IsEqualTo(native.GetArrayLength());
        var differences = new List<string>();
        for (var i = 0; i < items.Length; i++)
        {
            var item = items[i];
            await Assert.That(ThreadCatalogueOperations.GetItem(item.Item)).IsEqualTo(item);
            var roundTrip = JsonSerializer.Deserialize<ThreadCatalogueItemRecord>(JsonSerializer.Serialize(item));
            var projected = JsonSerializer.SerializeToElement(new
            {
                item = Snake(roundTrip.Item), name = roundTrip.Name, group = Snake(roundTrip.Group), group_name = roundTrip.GroupName,
                family = roundTrip.Family is { } family ? Snake(family) : null,
                sides = new { external = roundTrip.SupportsExternal, @internal = roundTrip.SupportsInternal },
                unit = Snake(roundTrip.Unit), profile = Snake(roundTrip.Profile), off_list_sizes = roundTrip.SupportsOffListSizes,
                tip = roundTrip.UsesIso4753Tip ? "iso4753" : null,
            });
            Compare(projected, native[i], item.Name, differences);
        }
        await Assert.That(string.Join(Environment.NewLine, differences.Take(30))).IsEqualTo(string.Empty);
    }

    [Test]
    [Arguments("representatives")]
    [Arguments("callouts")]
    public async Task Should_match_the_portable_ops_result_after_json_round_trip(string key)
    {
        var native = await Read(key);
        var differences = new List<string>();
        foreach (var row in native.EnumerateArray())
        {
            var designation = row[0].GetString()!;
            var found = ThreadCatalogueOperations.TryFind(designation, out var thread, out var refusal);
            if (found != (row[1].ValueKind != JsonValueKind.Null))
            {
                differences.Add($"{designation}: expected {(found ? "refusal" : "thread record")}.");
                continue;
            }
            if (found)
            {
                var roundTrip = JsonSerializer.Deserialize<CatalogueThreadRecord>(JsonSerializer.Serialize(thread))!;
                Compare(ProjectThread(roundTrip), row[1], designation, differences);
            }
            else
            {
                var roundTrip = JsonSerializer.Deserialize<ThreadCatalogueRefusalRecord>(JsonSerializer.Serialize(refusal));
                CompareRefusal(roundTrip, row[2], designation, differences);
            }
        }
        await Assert.That(string.Join(Environment.NewLine, differences.Take(30))).IsEqualTo(string.Empty);
    }

    private static JsonElement ProjectThread(CatalogueThreadRecord thread) => JsonSerializer.SerializeToElement(new
    {
        designation = thread.Designation, listed = thread.IsListed, starts = thread.Starts, left_hand = thread.IsLeftHanded, @class = thread.ClassName,
        item = Snake(thread.Item), group = Snake(thread.Group), unit = Snake(thread.Unit), dimensions = ProjectDimensions(thread.Dimensions),
        dimensions_mm = ProjectDimensions(thread.DimensionsMillimetres), form = new
        {
            profile = Snake(thread.Form.Profile), flanks = thread.Form.Flanks is { } angles ? new[] { angles.FirstDegrees, angles.SecondDegrees } : null,
            included_angle = thread.Form.IncludedAngleDegrees, taper = thread.Form.TaperOnDiameter,
        },
        classes = thread.Classes.Select(c => new { name = c.Name, side = Snake(c.Side) }),
        standing = ProjectStanding(thread.Standing), nominal = thread.Nominal, custom = ProjectCustom(thread.CustomProfile),
    });

    private static object ProjectDimensions(ThreadDimensionsRecord d) => new
    {
        unit = Snake(d.Unit), major = d.MajorDiameter, pitch = d.Pitch, tpi = d.ThreadsPerInch, pitch_diameter = d.PitchDiameter,
        minor_internal = d.InternalMinorDiameter, root_external = d.ExternalMinorDiameter, major_internal = d.InternalMajorDiameter,
        thread_height = d.ThreadHeight, crest_clearance = d.CrestClearance,
        root_radius = d.ExternalRootRadii is { } radius ? new[] { radius.Minimum, radius.Maximum } : null,
        crest_root_radius = d.CrestAndRootRadius, pitch_diameter_at_small_end = d.PitchDiameterAtSmallEnd, effective_thread_length = d.EffectiveThreadLength,
    };

    private static object ProjectStanding(ThreadStandingRecord standing)
    {
        var name = Snake(standing.Kind);
        return standing.Kind == ThreadStandingKindRecord.Publishers
            ? new { type = name, account = standing.Sources is null ? null : new { sizes = Basis(standing.Sizes), dimensions = Basis(standing.Dimensions), sources = standing.Sources } }
            : new { type = name };
    }

    private static string? Basis(ThreadBasisRecord? basis) => basis switch
    {
        ThreadBasisRecord.InferredFromPublishedNumbers => "inferred_from_the_numbers",
        ThreadBasisRecord.SuppliedSizeList => "no_rule_a_true_input",
        _ => null,
    };

    private static object? ProjectCustom(CustomThreadProfileRecord? custom) => custom switch
    {
        { Form: CustomThreadFormRecord.V } value => new { v = value.IncludedAngleDegrees },
        { } value => Snake(value.Form),
        _ => null,
    };

    private static void CompareRefusal(ThreadCatalogueRefusalRecord refusal, JsonElement expected, string description, List<string> differences)
    {
        var type = expected.GetProperty("type").GetString();
        var actual = refusal.Kind == ThreadCatalogueRefusalKindRecord.Refused ? "not_found" : Snake(refusal.Kind);
        if (actual != type)
            differences.Add($"{description}: expected refusal {type}, got {actual}.");
        if (expected.TryGetProperty("class", out var writtenClass) && refusal.WrittenClass != writtenClass.GetString())
            differences.Add($"{description}: a different class was refused.");
        if (expected.TryGetProperty("named", out var named) &&
            (refusal.NamedItem is not { } item || Snake(item) != named.GetString() || refusal.FoundDesignation != expected.GetProperty("found").GetString()))
            differences.Add($"{description}: the series mismatch details differ.");
    }

    internal static void Compare(JsonElement actual, JsonElement expected, string field, List<string> differences)
    {
        if (actual.ValueKind == JsonValueKind.Object && expected.ValueKind == JsonValueKind.Object)
        {
            foreach (var property in expected.EnumerateObject())
            {
                if (actual.TryGetProperty(property.Name, out var value))
                    Compare(value, property.Value, field + "." + property.Name, differences);
                else
                    differences.Add($"{field}: missing {property.Name}.");
            }
            if (actual.EnumerateObject().Count() != expected.EnumerateObject().Count())
                differences.Add($"{field}: object field counts differ.");
            return;
        }
        if (actual.ValueKind == JsonValueKind.Array && expected.ValueKind == JsonValueKind.Array && actual.GetArrayLength() == expected.GetArrayLength())
        {
            for (var i = 0; i < actual.GetArrayLength(); i++)
                Compare(actual[i], expected[i], $"{field}[{i}]", differences);
            return;
        }
        if (actual.ValueKind == JsonValueKind.Number && expected.ValueKind == JsonValueKind.Number)
        {
            var target = expected.GetDouble();
            if (Math.Abs(actual.GetDouble() - target) <= Math.Max(1, Math.Abs(target)) * 1e-10)
                return;
        }
        else if (JsonElement.DeepEquals(actual, expected))
            return;

        differences.Add($"{field}: expected {expected}, got {actual}.");
    }

    internal static string Snake<T>(T value) where T : struct, Enum => JsonNamingPolicy.SnakeCaseLower.ConvertName(value.ToString());
    private static async Task<JsonElement> Read(string key) => (await SolidCoreReference.ReadRecord(Fixture, Override, key)).Record;
}
