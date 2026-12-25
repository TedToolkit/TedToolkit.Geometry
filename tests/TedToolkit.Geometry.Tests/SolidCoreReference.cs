using System.Text.Json;

namespace TedToolkit.Geometry.Tests;

internal static class SolidCoreReference
{
    internal static async Task<IReadOnlyDictionary<string, double[]>> ReadObservations(string fixture, string referenceVariable) =>
        (await ReadSnapshot(fixture, referenceVariable)).Observations;

    internal static async Task<(JsonElement Record, IReadOnlyDictionary<string, double[]> Observations)> ReadRecord(
        string fixture, string referenceVariable, string name)
    {
        var snapshot = await ReadSnapshot(fixture, referenceVariable);
        if (snapshot.Records is null || !snapshot.Records.TryGetValue(name, out var record))
            throw new InvalidDataException($"The pinned fixture did not export {name}.");
        return (record, snapshot.Observations);
    }

    private static async Task<Snapshot> ReadSnapshot(string fixture, string referenceVariable)
    {
        var directory = Path.Combine(AppContext.BaseDirectory, "Reference");
        var pin = JsonSerializer.Deserialize<SourcePin>(File.ReadAllText(Path.Combine(directory, "solidcore-pin.json")),
            JsonSerializerOptions.Web)!;
        var path = Environment.GetEnvironmentVariable(referenceVariable) ?? Path.Combine(directory, $"{fixture}.solidcore.json");
        var snapshot = JsonSerializer.Deserialize<Snapshot>(File.ReadAllText(path), JsonSerializerOptions.Web)!;
        var current = snapshot.SourceCommit == pin.Commit;
        var expected = current
            ? new FixturePin(pin.Commit, pin.RustToolchain, pin.SolidCraftCommit, pin.SourceTree)
            : pin.HistoricalFixturePins.SingleOrDefault(source => source.Commit == snapshot.SourceCommit)
                ?? new FixturePin(pin.LegacyFixtureCommit, pin.RustToolchain, null, null);
        await Assert.That(snapshot.SourceCommit).IsEqualTo(expected.Commit);
        await Assert.That(snapshot.RustToolchain).IsEqualTo(expected.RustToolchain);
        if (current || snapshot.SolidCraftCommit is not null || snapshot.SourceTree is not null)
        {
            await Assert.That(snapshot.SolidCraftCommit).IsEqualTo(expected.SolidCraftCommit);
            await Assert.That(snapshot.SourceTree).IsEqualTo(expected.SourceTree);
        }
        return snapshot;
    }

    private sealed record SourcePin(string Commit, string LegacyFixtureCommit, string RustToolchain,
        string SolidCraftCommit, string SourceTree, FixturePin[] HistoricalFixturePins);
    private sealed record FixturePin(string Commit, string RustToolchain, string? SolidCraftCommit, string? SourceTree);
    private sealed record Snapshot(string SourceCommit, string RustToolchain, string? SolidCraftCommit, string? SourceTree,
        Dictionary<string, double[]> Observations, Dictionary<string, JsonElement>? Records);
}
