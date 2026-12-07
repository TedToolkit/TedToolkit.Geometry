// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the setback corner record in SolidCore's surface/procedural_blend/record.rs.

using System.Collections.Immutable;
using System.Text.Json.Serialization;
using static TedToolkit.Geometry.Record.BrepRecord;

namespace TedToolkit.Geometry.Record;

/// <summary>Represents a setback support in model coordinates.</summary>
/// <param name="Point">A point on a plane, a point on a cylinder or cone axis, or the center of a sphere.</param>
/// <param name="Normal">The nonzero normal directed out of the material.</param>
public readonly record struct SetbackPlaneRecord(Coordinate3 Point, Coordinate3 Normal)
{
    /// <summary>Gets the curved support's parameters when present. The default represents a plane.</summary>
    [JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingNull)]
    public SetbackQuadricRecord? Quadric { get; init; }
}

/// <summary>Represents the kind of a curved setback support.</summary>
public enum SetbackQuadricKind
{
    /// <summary>A circular cylinder.</summary>
    Cylinder,
    /// <summary>A circular cone.</summary>
    Cone,
    /// <summary>A sphere.</summary>
    Sphere,
}

/// <summary>Represents a curved support of a G1 setback.</summary>
/// <param name="Kind">The analytic geometry of the support.</param>
/// <param name="Axis">The finite nonzero axis, which may have any direction for spheres.</param>
/// <param name="Radius">The radius at the recorded point. A cone can use zero at its apex.</param>
/// <param name="Slope">The signed change of radius per unit distance along a cone's axis, or zero for a cylinder or sphere.</param>
/// <param name="MaterialInside">Whether the material lies inside the quadric.</param>
public readonly record struct SetbackQuadricRecord(SetbackQuadricKind Kind, Coordinate3 Axis, double Radius, double Slope,
    bool MaterialInside);

/// <summary>Stores one round and its section at the edge of the setback fill.</summary>
/// <param name="Form">The round's spline in its original chart.</param>
/// <param name="AlongU">True when the rails run along U and false when they run along V.</param>
/// <param name="End">The finite rail parameter at the end section.</param>
/// <param name="CornerAbove">Whether the corner lies at rail parameters above the end.</param>
public sealed record SetbackRoundRecord(SplineSurfaceRecord Form, bool AlongU, double End, bool CornerAbove);

/// <summary>Stores the common inputs for rebuilding a setback fill.</summary>
/// <param name="Planes">The supporting planes or quadrics, in their authored order.</param>
/// <param name="Rounds">The retained rounds and their end sections.</param>
/// <param name="Order">The continuity order of the fill, one for G1 or two for G2.</param>
/// <param name="Tolerance">The finite positive model-space tolerance.</param>
/// <param name="Convex">Whether the corner removes material.</param>
/// <param name="Containment">The saved bound on how far the fill extends past its supports.</param>
public sealed record SetbackFillRecord(ImmutableArray<SetbackPlaneRecord> Planes, ImmutableArray<SetbackRoundRecord> Rounds,
    int Order, double Tolerance, bool Convex, double Containment)
{
    /// <summary>Validates the support and round data.</summary>
    /// <exception cref="ArgumentException">The record is incomplete or contains invalid values.</exception>
    public void ValidateStructure()
    {
        Require(!Planes.IsDefault && !Rounds.IsDefault && Planes.Length == Rounds.Length && Planes.Length >= 3,
            "A setback fill requires at least three supports and one round per support.");
        Require(Order is 1 or 2 && Tolerance > 0 && double.IsFinite(Tolerance) && double.IsFinite(Containment),
            "Invalid setback continuity or containment values.");
        foreach (var plane in Planes)
        {
            Require(plane.Point.IsFinite && plane.Normal.IsFinite && plane.Normal != default,
                "A setback support must have a finite point and nonzero normal.");
            if (plane.Quadric is not { } quadric)
                continue;
            Require(Order == 1 && quadric.Axis.IsFinite && quadric.Axis != default &&
                double.IsFinite(quadric.Radius) && double.IsFinite(quadric.Slope),
                "A curved setback support requires finite geometry and G1 continuity.");
            var valid = quadric.Kind switch
            {
                SetbackQuadricKind.Cylinder => quadric.Radius > 0 && quadric.Slope == 0,
                SetbackQuadricKind.Sphere => quadric.Radius > 0 && quadric.Slope == 0,
                SetbackQuadricKind.Cone => quadric.Radius >= 0 &&
                    Math.Abs(Math.Atan(quadric.Slope)) is >= 1e-12 and < Math.PI / 2,
                _ => false,
            };
            Require(valid, "A curved setback support has invalid radius, axis, or slope.");
        }
        foreach (var round in Rounds)
        {
            Require(round is not null && round.Form is not null && double.IsFinite(round.End),
                "A setback round requires a spline form and a finite end parameter.");
            round.Form.ValidateStructure();
        }
    }
}

/// <summary>Identifies a patch within the construction of a setback fill.</summary>
/// <param name="Fill">The common fill construction.</param>
/// <param name="PatchIndex">The zero-based patch index, with round-adjacent patches first.</param>
public sealed record SetbackCornerDefinitionRecord(SetbackFillRecord Fill, int PatchIndex) : SurfaceRecord
{
    /// <summary>Validates the fill and the selected patch.</summary>
    /// <exception cref="ArgumentException">The fill or patch index is invalid.</exception>
    public void ValidateStructure()
    {
        Require(Fill is not null, "A setback corner patch requires a fill definition.");
        Fill.ValidateStructure();
        Require(PatchIndex >= 0 && PatchIndex / 2 < Fill.Planes.Length, "The setback patch is outside its fill.");
    }
}

/// <summary>Stores a setback patch with its exact authored spline chart.</summary>
/// <param name="Definition">The construction of this patch.</param>
/// <param name="Form">The spline to check against the reconstruction.</param>
public sealed record SetbackCornerSurfaceRecord(SetbackCornerDefinitionRecord Definition, SplineSurfaceRecord Form) : SurfaceRecord
{
    /// <summary>Validates the construction and the spline structure.</summary>
    /// <exception cref="ArgumentException">A required input is missing or invalid.</exception>
    public void ValidateStructure()
    {
        Require(Definition is not null && Form is not null, "A setback corner surface requires a definition and a form.");
        Definition.ValidateStructure();
        Form.ValidateStructure();
    }
}
