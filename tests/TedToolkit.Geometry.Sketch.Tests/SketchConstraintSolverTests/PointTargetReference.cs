using System.Text.Json;

namespace TedToolkit.Geometry.Sketch.Tests.SketchConstraintSolverTests;

internal sealed record PointTargetReference(string Name, bool Succeeded, double[][] Points, bool Folded)
{
    internal static PointTargetReference Read(string name)
    {
        var path = Path.Combine(AppContext.BaseDirectory, "Reference", "point_targets.solidcraft.json");
        using var input = File.OpenRead(path);
        var reference = JsonSerializer.Deserialize<NativeRun>(input, JsonSerializerOptions.Web);
        if (reference?.Commit != "13a6beea21ffc0b256c746c4d794a2e9fa572c89")
            throw new InvalidDataException("The point target reference must match the SolidCraft pin.");

        return reference.Cases.Single(record => record.Name == name);
    }

    internal Point2d PointAt(int index) => new(Points[index][0], Points[index][1]);

    private sealed record NativeRun(string Commit, PointTargetReference[] Cases);
}
