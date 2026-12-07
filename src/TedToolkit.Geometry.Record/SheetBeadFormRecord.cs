// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's portable formed-bead geometry. See NOTICE.

using System.Collections.Immutable;
using System.Text.Json.Serialization;

namespace TedToolkit.Geometry.Record;

/// <summary>The part of a bead skin occupied by a face.</summary>
public enum SheetBeadFacePartRecord
{
    /// <summary>The central flat crown.</summary>
    Crown,
    /// <summary>The side to the left when viewed from the sheet surface along the centerline.</summary>
    Left,
    /// <summary>The side to the right when viewed from the sheet surface along the centerline.</summary>
    Right,
    /// <summary>The ramp at the start of the centerline.</summary>
    StartRamp,
    /// <summary>The ramp at the end of the centerline.</summary>
    EndRamp,
}

/// <summary>The section piece that supports a side or ramp face.</summary>
public enum SheetBeadProfilePartRecord
{
    /// <summary>The round joining the base face to the straight section.</summary>
    BaseBend,
    /// <summary>The straight part of the side or ramp.</summary>
    Straight,
    /// <summary>The round joining the straight section to the crown.</summary>
    CrownBend,
}

/// <summary>The location of a face in one of the two bead skins.</summary>
/// <param name="IsTop">True for the skin that continues the sheet's authored surface.</param>
/// <param name="Part">The crown, side or end ramp.</param>
/// <param name="Section">The section piece, or null for the crown.</param>
public readonly record struct SheetBeadFaceIdRecord(bool IsTop, SheetBeadFacePartRecord Part, SheetBeadProfilePartRecord? Section);

/// <summary>A directed boundary edge of a portable bead form.</summary>
[JsonPolymorphic]
[JsonDerivedType(typeof(SheetBeadEdgeRecord.Line), "line")]
[JsonDerivedType(typeof(SheetBeadEdgeRecord.CubicChain), "cubic-chain")]
public abstract record SheetBeadEdgeRecord
{
    /// <summary>A straight boundary segment.</summary>
    /// <param name="Start">The spatial start.</param>
    /// <param name="End">The spatial end.</param>
    public sealed record Line(Coordinate3 Start, Coordinate3 End) : SheetBeadEdgeRecord;

    /// <summary>A continuous chain of cubic Bézier crease segments.</summary>
    /// <param name="Controls">The ordered controls, sharing one endpoint between consecutive four-control spans.</param>
    public sealed record CubicChain(ImmutableArray<Coordinate3> Controls) : SheetBeadEdgeRecord;
}

/// <summary>The circular arc and linear sweep supporting a bead face.</summary>
/// <param name="Start">The first endpoint of the arc.</param>
/// <param name="Midpoint">A point between the endpoints along the arc.</param>
/// <param name="End">The final endpoint of the arc.</param>
/// <param name="Sweep">The vector along which the arc is swept.</param>
public readonly record struct SheetBeadExtrusionRecord(Coordinate3 Start, Coordinate3 Midpoint, Coordinate3 End, Coordinate3 Sweep);

/// <summary>A portable face in one of the formed bead's skins.</summary>
/// <param name="Id">The face's position in the bead.</param>
/// <param name="Boundary">The ordered edges traversed about the outward side.</param>
/// <param name="Extrusion">The circular extrusion support, or null for a planar face.</param>
/// <param name="Probe">A point on the face.</param>
/// <param name="Outward">A direction away from material at the probe.</param>
public sealed record SheetBeadFormFaceRecord(SheetBeadFaceIdRecord Id, ImmutableArray<SheetBeadEdgeRecord> Boundary,
    SheetBeadExtrusionRecord? Extrusion, Coordinate3 Probe, Coordinate3 Outward);

/// <summary>The two formed skins and the opening they leave in the original panel faces.</summary>
/// <param name="Opening">The four clockwise corners in the developed flat sheet.</param>
/// <param name="Center">The opening's center in the developed flat sheet.</param>
/// <param name="Faces">The two skins' 26 faces in construction order.</param>
public sealed record SheetBeadFormRecord(ImmutableArray<Coordinate2> Opening, Coordinate2 Center,
    ImmutableArray<SheetBeadFormFaceRecord> Faces);
