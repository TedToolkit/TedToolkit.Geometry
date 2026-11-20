using System.Security.Cryptography;
using System.Text;
using System.Text.Json;

namespace TedToolkit.Geometry.Tests;

internal static class SmlibReference
{
    private static readonly string ReferenceDirectory = Path.Combine(AppContext.BaseDirectory, "Reference");

    public static async Task<(TFixture[] Fixtures, TSample[] Samples)> LoadAsync<TFixture, TSample>(
        string fixtureName, string referenceVariable)
    {
        var fixtureText = File.ReadAllText(Path.Combine(ReferenceDirectory, $"{fixtureName}.json"))
            .ReplaceLineEndings("\n");
        var snapshotPath = Environment.GetEnvironmentVariable(referenceVariable)
                           ?? Path.Combine(ReferenceDirectory, $"{fixtureName}.smlib.json");
        var pin = ReadJson<SmlibPin>(Path.Combine(ReferenceDirectory, "smlib-pin.json"));
        var snapshot = ReadJson<SmlibSnapshot<TSample>>(snapshotPath);

        await Assert.That(snapshot.UsdBrepVersion).IsEqualTo(pin.WheelVersion);
        await Assert.That(snapshot.SourceCommit).IsEqualTo(pin.Commit);
        var fingerprint = Convert.ToHexStringLower(SHA256.HashData(Encoding.UTF8.GetBytes(fixtureText)));
        await Assert.That(snapshot.FixturesSha256).IsEqualTo(fingerprint);
        var fixtures = JsonSerializer.Deserialize<TFixture[]>(fixtureText, JsonSerializerOptions.Web)!;
        return (fixtures, snapshot.Samples);
    }

    public static async Task<double> AssertClose(double actual, double expected, string location)
    {
        var error = Math.Abs(actual - expected);
        var tolerance = 1e-12 + 1e-11 * Math.Abs(expected);
        await Assert.That(error).IsLessThanOrEqualTo(tolerance).Because(location);
        return error;
    }

    private static T ReadJson<T>(string path) =>
        JsonSerializer.Deserialize<T>(File.ReadAllText(path), JsonSerializerOptions.Web)!;

    private sealed record SmlibPin(string WheelVersion, string Commit);

    private sealed record SmlibSnapshot<TSample>(
        string UsdBrepVersion, string SourceCommit, string FixturesSha256, TSample[] Samples);
}
