using System.Collections.Immutable;
using System.Text.Json.Serialization;

namespace TedToolkit.Geometry.Record;

/// <summary>A portable infinite line in the geometry of a mid-sheet joint.</summary>
public readonly record struct MidJointLineRecord(Coordinate3 Point, Coordinate3 Direction);

/// <summary>A planar ellipse in space represented by its center and conjugate semiaxis vectors.</summary>
public readonly record struct MidJointEllipseRecord(Coordinate3 Center, Coordinate3 Major, Coordinate3 Minor);

/// <summary>The analytic geometry of a portable plane-cylinder section.</summary>
[JsonPolymorphic]
[JsonDerivedType(typeof(MidJointCylinderSectionRecord.Lines), "lines")]
[JsonDerivedType(typeof(MidJointCylinderSectionRecord.Ellipse), "ellipse")]
public abstract record MidJointCylinderSectionRecord
{
    /// <summary>A pair of axial lines or a single tangent line.</summary>
    public sealed record Lines(ImmutableArray<MidJointLineRecord> Curves) : MidJointCylinderSectionRecord;

    /// <summary>An exact ellipse with its circle-compatibility and resolvable-tilt flags.</summary>
    public sealed record Ellipse(MidJointEllipseRecord Curve, bool IsSquare, bool IsTilted) : MidJointCylinderSectionRecord;
}

/// <summary>A circular joint and the inner and outer radii of its adjoining cylindrical wall.</summary>
public readonly record struct MidJointCircleRecord(Coordinate2 Center, double Radius, double InnerRadius, double OuterRadius);

/// <summary>A flat sheet after attempting its circular joins in input order.</summary>
/// <param name="Shared">Remaining sheet material with successful joints on its boundary.</param>
/// <param name="FilledOver">Material area still filled over openings.</param>
/// <param name="Joined">Indices of successful circle joints.</param>
/// <param name="Partial">Indices where contact covered only part of the required band.</param>
public sealed record MidJointCircleResultRecord(ImmutableArray<PlanarProfileRegionRecord> Shared, double FilledOver,
    ImmutableArray<int> Joined, ImmutableArray<int> Partial);
