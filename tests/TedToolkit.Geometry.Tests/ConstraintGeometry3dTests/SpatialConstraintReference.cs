using System.Text.Json;
using System.Text.Json.Serialization;

namespace TedToolkit.Geometry.Tests.ConstraintGeometry3dTests;

internal static class SpatialConstraintReference
{
    private static readonly Lazy<Snapshot> Data = new(Read);

    public static IReadOnlyDictionary<string, double[][]> Residuals => Data.Value.Residuals;

    public static IReadOnlyDictionary<string, double[]> Constructions => Data.Value.Constructions;

    public static async Task Match(double actual, double expected)
    {
        if (double.IsFinite(expected))
            await Assert.That(actual).IsEqualTo(expected).Within(3e-13 * Math.Max(1, Math.Abs(expected)));
        else
            await Assert.That(actual.Equals(expected)).IsTrue();
    }

    private static Snapshot Read()
    {
        var path = Path.Combine(AppContext.BaseDirectory, "Reference", "spatial_constraints.solidcore.json");
        using var file = File.OpenRead(path);
        var snapshot = JsonSerializer.Deserialize<Snapshot>(file, new JsonSerializerOptions(JsonSerializerDefaults.Web)
        {
            NumberHandling = JsonNumberHandling.AllowNamedFloatingPointLiterals,
        });
        if (snapshot is not
            {
                SolidCraftCommit: "13a6beea21ffc0b256c746c4d794a2e9fa572c89",
                SourceCommit: "d8b62e4fedef39826d12e5956c7ebcd4402c23e6",
                SourceTree: "61967f24afbc4a30f2de219c84eb7c8329f210c1",
                RustToolchain: "1.99.1",
            })
            throw new InvalidDataException("The spatial constraint snapshot must come from the fixed SolidCraft tree.");
        return snapshot;
    }

    private sealed record Snapshot(string SolidCraftCommit, string SourceCommit, string SourceTree, string RustToolchain,
        Dictionary<string, double[][]> Residuals, Dictionary<string, double[]> Constructions);
}
