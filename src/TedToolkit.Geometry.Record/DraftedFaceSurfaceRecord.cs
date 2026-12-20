// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts DraftRecord and SupportRecord from solidcore/src/surface/procedural_blend/record.rs.

namespace TedToolkit.Geometry.Record;

/// <summary>Stores a draft's neutral plane, unit pull direction, and signed angle.</summary>
/// <param name="NeutralOrigin">The origin of the neutral plane.</param>
/// <param name="NeutralNormal">The unit normal of the neutral plane.</param>
/// <param name="PullDirection">The unit pull direction.</param>
/// <param name="AngleRadians">The signed draft angle in radians.</param>
public sealed record SurfaceDraftRecord(Coordinate3 NeutralOrigin, Coordinate3 NeutralNormal, Coordinate3 PullDirection,
    double AngleRadians);

/// <summary>Pairs a drafted or source spline with its analytic support.</summary>
/// <param name="Support">The plane, circular cylinder, or cone containing the spline.</param>
/// <param name="Form">The spline in its authored UV chart.</param>
public sealed record DraftSupportRecord(SurfaceRecord Support, SplineSurfaceRecord Form);

/// <summary>Stores a drafted spline and the inputs that reproduce its analytic support.</summary>
/// <param name="Source">The support and authored chart before drafting.</param>
/// <param name="Outward">Whether the source chart normal is outward on the body.</param>
/// <param name="Draft">The operation inputs.</param>
/// <param name="Net">The resulting support and authored spline chart.</param>
public sealed record DraftedFaceSurfaceRecord(DraftSupportRecord Source, bool Outward, SurfaceDraftRecord Draft,
    DraftSupportRecord Net) : SurfaceRecord;

/// <summary>Stores a retained radial draft against the conic label and spline form of a B-rep face.</summary>
/// <param name="Source">The original cylindrical or conical support and authored chart.</param>
/// <param name="Outward">Whether the original chart normal was outward on the source body.</param>
/// <param name="Draft">The defining neutral plane, pull direction, and angle.</param>
public sealed record DraftFaceDefinitionRecord(DraftSupportRecord Source, bool Outward, SurfaceDraftRecord Draft)
{
    /// <summary>Checks the source kind, spline structure, and finite draft inputs.</summary>
    /// <exception cref="ArgumentException">The definition has an invalid structure.</exception>
    public void ValidateStructure()
    {
        BrepRecord.Require(Source is not null && Source.Support is (PlanarSurfaceRecord or CylinderSurfaceRecord or ConeSurfaceRecord) &&
            Source.Form is not null, "A face draft requires a planar, cylindrical, or conical source and its spline form.");
        BrepRecord.Require(Draft is not null && Draft.NeutralOrigin.IsFinite && Draft.NeutralNormal.IsFinite &&
            Draft.PullDirection.IsFinite && double.IsFinite(Draft.AngleRadians), "Invalid face draft inputs.");
        Source.Form.ValidateStructure();
    }
}
