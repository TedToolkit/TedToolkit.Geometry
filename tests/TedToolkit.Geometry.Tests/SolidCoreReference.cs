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
        var expectedCommit = snapshot.SourceCommit == pin.LegacyFixtureCommit ? pin.LegacyFixtureCommit : pin.Commit;
        await Assert.That(snapshot.SourceCommit).IsEqualTo(expectedCommit);
        await Assert.That(snapshot.RustToolchain).IsEqualTo(pin.RustToolchain);
        return snapshot;
    }

    private sealed record SourcePin(string Commit, string LegacyFixtureCommit, string RustToolchain);
    private sealed record Snapshot(string SourceCommit, string RustToolchain, Dictionary<string, double[]> Observations,
        Dictionary<string, JsonElement>? Records);
}
