using System.Text.Json;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Tests.ThreadCatalogueRecordTests;

namespace TedToolkit.Geometry.Tests;

internal sealed class ThreadCatalogueGrooveTests
{
    private const string Fixture = "thread_catalogue_grooves";
    private const string Override = "TEDTOOLKIT_THREAD_CATALOGUE_GROOVES_REFERENCE";

    [Test]
    [Arguments("basic")]
    [Arguments("modelled")]
    [Arguments("cases")]
    public async Task Should_match_basic_and_modelled_grooves_and_their_crest_diameters(string key)
    {
        var (native, _) = await SolidCoreReference.ReadRecord(Fixture, Override, key);
        var discrepancies = new List<string>();
        foreach (var row in native.EnumerateArray())
        {
            var designation = row[0].GetString()!;
            var side = Enum.Parse<ThreadSideRecord>(row[1].GetString()!, ignoreCase: true);
            ThreadClassRecord? toleranceClass = row[2].ValueKind == JsonValueKind.Null ? null : new ThreadClassRecord(row[2].GetProperty("name").GetString()!,
                Enum.Parse<ThreadSideRecord>(row[2].GetProperty("side").GetString()!, ignoreCase: true));
            var description = $"{designation} {side} {toleranceClass}";
            var found = ThreadCatalogueOperations.TryGetGroove(designation, side, out var groove, out var refusal, toleranceClass);
            if (found != (row[3].ValueKind != JsonValueKind.Null))
                discrepancies.Add($"{description}: expected {(found ? "a refusal" : "a cutting groove")}.");
            else if (found)
            {
                var restored = JsonSerializer.Deserialize<ThreadGrooveRecord>(JsonSerializer.Serialize(groove));
                Compare(ProjectGroove(restored), row[3], description, discrepancies);
            }
            else
            {
                var expected = row[5].GetProperty("type").GetString();
                var actual = refusal.Kind == ThreadCatalogueRefusalKindRecord.Refused ? "not_found" : Snake(refusal.Kind);
                if (expected != actual)
                    discrepancies.Add($"{description}: expected {expected}, got {actual}.");
            }

            var hasDiameter = ThreadCatalogueOperations.TryGetModelledCrestDiameter(designation, side, out var diameter, out _, toleranceClass);
            if (hasDiameter != (row[4].ValueKind != JsonValueKind.Null) || (hasDiameter && Math.Abs(diameter - row[4].GetDouble()) > 1e-10))
                discrepancies.Add($"{description}: crest diameter differs from the pinned result.");
        }
        await Assert.That(string.Join(Environment.NewLine, discrepancies.Take(35))).IsEqualTo(string.Empty);
    }

    private static JsonElement ProjectGroove(ThreadGrooveRecord groove) => JsonSerializer.SerializeToElement(new
    {
        flank_lo = groove.NegativeFlankRadians, flank_hi = groove.PositiveFlankRadians, crest_r = groove.CrestRadius,
        crest_flat = groove.CrestFlatWidth, root_r = groove.RootRadius, basic_depth = groove.EngagementDepth,
        @internal = groove.Side == ThreadSideRecord.Internal, taper = groove.TaperOnDiameter,
        gauge_length = groove.GaugeLength, thread_length = groove.ThreadLength, pitch = groove.Pitch,
    });
}
