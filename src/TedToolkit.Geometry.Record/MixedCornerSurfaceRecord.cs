// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the mixed corner records in SolidCore's surface/procedural_blend/record.rs.

using System.Collections.Immutable;
using System.Text.Json.Serialization;
using static TedToolkit.Geometry.Record.BrepRecord;

namespace TedToolkit.Geometry.Record;

/// <summary>Stores the three ribbon coefficients and their rates at one end of a side.</summary>
/// <param name="Coefficients">The multipliers of position, tangent, and transverse direction.</param>
/// <param name="Derivatives">The multipliers' derivatives in the side parameter.</param>
public readonly record struct MixedCornerRibbonEndpointRecord(Coordinate3 Coefficients, Coordinate3 Derivatives);

/// <summary>Stores one side of a mixed corner and its transverse ribbon in homogeneous coordinates.</summary>
/// <param name="Boundary">The position curve on the unit interval.</param>
/// <param name="Direction">The transverse direction field, which may be omitted for chamfer sides.</param>
/// <param name="AlternateTangent">An optional field in place of the boundary's tangent.</param>
/// <param name="Start">The coefficients at parameter zero.</param>
/// <param name="End">The coefficients at parameter one.</param>
public sealed record MixedCornerRibbonRecord(HomogeneousSplineCurveRecord Boundary, HomogeneousSplineCurveRecord? Direction,
    HomogeneousSplineCurveRecord? AlternateTangent, MixedCornerRibbonEndpointRecord Start, MixedCornerRibbonEndpointRecord End);

/// <summary>Stores the Coons construction of a mixed round or chamfer corner.</summary>
/// <param name="ConvexRound">The convex blend in its trim chart.</param>
/// <param name="ConcaveRound">The concave blend in its trim chart.</param>
/// <param name="CommonPlane">The plane containing the shared conic.</param>
/// <param name="Ribbons">The two U-running sides followed by the two V-running sides.</param>
/// <param name="RoundParameters">The U and V trim coordinates in the supporting blend's chart.</param>
/// <param name="RoundIndex">Zero for the convex blend or one for the concave blend.</param>
/// <param name="TrimSide">The side index of the trim on the selected blend.</param>
/// <param name="ConicSide">The side index of the shared conic.</param>
/// <param name="Transposed">Whether the rule exchanges U and V to orient the patch.</param>
/// <param name="Tolerance">The finite positive model-space tolerance for matching the rule and supports.</param>
public sealed record MixedCornerDefinitionRecord(SplineSurfaceRecord ConvexRound, SplineSurfaceRecord ConcaveRound,
    PlanarSurfaceRecord CommonPlane, ImmutableArray<MixedCornerRibbonRecord> Ribbons, HomogeneousSplineCurveRecord RoundParameters,
    int RoundIndex, int TrimSide, int ConicSide, bool Transposed, double Tolerance) : SurfaceRecord
{
    /// <summary>Uses the position-only Coons rule with wall weighting where applicable.</summary>
    [JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingDefault)]
    public bool IsChamfer { get; init; }

    /// <summary>Validates references, the four ribbon records, spline structure, and finite coefficients.</summary>
    /// <exception cref="ArgumentException">A record is incomplete or a structural value is invalid.</exception>
    public void ValidateStructure()
    {
        Require(ConvexRound is not null && ConcaveRound is not null && CommonPlane is not null,
            "A mixed corner requires its two blends and common plane.");
        Require(!Ribbons.IsDefault && Ribbons.Length == 4 && RoundIndex is 0 or 1 && (uint)TrimSide < 4 && (uint)ConicSide < 4 &&
            Tolerance > 0 && double.IsFinite(Tolerance), "Invalid mixed corner side indices or tolerance.");
        ConvexRound.ValidateStructure();
        ConcaveRound.ValidateStructure();
        Require(CommonPlane switch
        {
            PlaneSurfaceRecord plane => plane.Origin.IsFinite && plane.AxisU.IsFinite && plane.AxisV.IsFinite,
            PlaneThroughPointsRecord plane => plane.Origin.IsFinite && plane.PointU.IsFinite && plane.PointV.IsFinite,
            _ => false,
        }, "The mixed corner requires finite affine plane data.");
        ValidateUnitCurve(RoundParameters);
        foreach (var side in Ribbons)
        {
            Require(side is not null, "A mixed corner ribbon is missing.");
            ValidateUnitCurve(side.Boundary);
            if (!IsChamfer || side.Direction is not null)
                ValidateUnitCurve(side.Direction);
            if (side.AlternateTangent is { } tangent)
                ValidateUnitCurve(tangent);
            Require(side.Start.Coefficients.IsFinite && side.Start.Derivatives.IsFinite &&
                side.End.Coefficients.IsFinite && side.End.Derivatives.IsFinite, "A mixed ribbon requires finite endpoint coefficients.");
        }
    }

    private static void ValidateUnitCurve(HomogeneousSplineCurveRecord? curve)
    {
        Require(curve is not null, "A mixed corner curve is missing.");
        ValidateCurve(curve);
        Require(curve.Knots[curve.Degree] == 0 && curve.Knots[curve.Controls.Length] == 1,
            "Mixed corner curves use the unit interval.");
    }
}

/// <summary>Stores a mixed corner's construction and the spline evaluated in its authored surface chart.</summary>
/// <param name="Definition">The Coons construction and supporting geometry.</param>
/// <param name="Form">The modeled spline form to certify against the definition.</param>
public sealed record MixedCornerSurfaceRecord(MixedCornerDefinitionRecord Definition, SplineSurfaceRecord Form) : SurfaceRecord
{
    /// <summary>Validates the structure of the mixed corner definition and its modeled form.</summary>
    /// <exception cref="ArgumentException">A required input is missing or invalid.</exception>
    public void ValidateStructure()
    {
        Require(Definition is not null && Form is not null, "A mixed corner surface requires a definition and a form.");
        Definition.ValidateStructure();
        Form.ValidateStructure();
    }
}
