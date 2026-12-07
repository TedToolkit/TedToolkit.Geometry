using System.Text.Json.Serialization;

namespace TedToolkit.Geometry.Record;

/// <summary>A portable outward plane specified by a point and a normal direction.</summary>
public readonly record struct OutwardPlaneRecord(Coordinate3 Point, Coordinate3 Normal);

/// <summary>A portable description of material between two thin-wall supports.</summary>
[JsonPolymorphic]
[JsonDerivedType(typeof(MidSheetWallRecord.Flat), "flat")]
[JsonDerivedType(typeof(MidSheetWallRecord.Drafted), "drafted")]
[JsonDerivedType(typeof(MidSheetWallRecord.Round), "round")]
public abstract record MidSheetWallRecord
{
    /// <summary>A slab behind an outward plane.</summary>
    public sealed record Flat(OutwardPlaneRecord Face, double Thickness) : MidSheetWallRecord;

    /// <summary>A wedge behind both outward planes.</summary>
    public sealed record Drafted(OutwardPlaneRecord First, OutwardPlaneRecord Second) : MidSheetWallRecord;

    /// <summary>A shell between cylindrical radii on a shared axis.</summary>
    public sealed record Round(Coordinate3 AxisPoint, Coordinate3 AxisDirection, double InnerRadius, double OuterRadius) : MidSheetWallRecord;
}
