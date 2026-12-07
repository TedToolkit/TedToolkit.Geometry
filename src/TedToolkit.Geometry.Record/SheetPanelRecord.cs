using System.Collections.Immutable;
using System.Text.Json.Serialization;

namespace TedToolkit.Geometry.Record;

/// <summary>The portable surface chart of a sheet panel.</summary>
[JsonPolymorphic]
[JsonDerivedType(typeof(SheetPanelSurfaceRecord.Plane), "plane")]
[JsonDerivedType(typeof(SheetPanelSurfaceRecord.Cylinder), "cylinder")]
[JsonDerivedType(typeof(SheetPanelSurfaceRecord.Cone), "cone")]
public abstract record SheetPanelSurfaceRecord
{
    /// <summary>A planar chart with length parameters.</summary>
    public sealed record Plane : SheetPanelSurfaceRecord;

    /// <summary>An axial length and angular chart for a cylinder.</summary>
    /// <param name="Radius">The authored surface radius.</param>
    /// <param name="MaterialInward">Whether positive material depth points toward the axis.</param>
    public sealed record Cylinder(double Radius, bool MaterialInward) : SheetPanelSurfaceRecord;

    /// <summary>A ruling length and angular chart for a cone.</summary>
    /// <param name="HalfAngleRadians">The angle between the ruling and the axis.</param>
    /// <param name="MaterialInward">Whether positive material depth points toward the axis.</param>
    public sealed record Cone(double HalfAngleRadians, bool MaterialInward) : SheetPanelSurfaceRecord;
}

/// <summary>A portable neutral panel region and the origin of each boundary segment.</summary>
/// <param name="Region">The flat outer boundary and holes.</param>
/// <param name="SourceSegments">Authored segment indices for the outer loop and each hole. Rip edges have index −1.</param>
public sealed record DevelopedSheetPanelRecord(PlanarProfileRegionRecord Region, ImmutableArray<ImmutableArray<int>> SourceSegments)
{
    /// <summary>Gets the rip joint index for replacement edges, with null for authored edges.</summary>
    /// <remarks>The outer loop comes first. An empty array denotes a panel without rip replacements.</remarks>
    public ImmutableArray<ImmutableArray<int?>> RipJoints { get; init; } = [];
}
