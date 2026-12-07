// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's bead form geometry. See NOTICE.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>The part of a bead skin occupied by a face.</summary>
public enum SheetBeadFacePart
{
    /// <summary>The central flat crown.</summary>
    Crown,
    /// <summary>The left side when viewed from the sheet surface along the centerline.</summary>
    Left,
    /// <summary>The right side when viewed from the sheet surface along the centerline.</summary>
    Right,
    /// <summary>The ramp at the start of the centerline.</summary>
    StartRamp,
    /// <summary>The ramp at the end of the centerline.</summary>
    EndRamp,
}

/// <summary>The part of a side or ramp section that produces a bead face.</summary>
public enum SheetBeadProfilePart
{
    /// <summary>The round joining the base face to the straight section.</summary>
    BaseBend,
    /// <summary>The straight part of the side or ramp.</summary>
    Straight,
    /// <summary>The round joining the straight section to the crown.</summary>
    CrownBend,
}

/// <summary>A stable identifier for one of the two bead skins' faces.</summary>
/// <param name="IsTop">True for the skin continuing the sheet's authored surface.</param>
/// <param name="Part">The crown, a side, or an end ramp.</param>
/// <param name="Section">The section piece, or null for the crown.</param>
public readonly record struct SheetBeadFaceId(bool IsTop, SheetBeadFacePart Part, SheetBeadProfilePart? Section = null);

/// <summary>A directed boundary edge of a formed bead face.</summary>
public abstract record SheetBeadEdge
{
    /// <summary>A straight boundary segment.</summary>
    /// <param name="Start">The spatial start.</param>
    /// <param name="End">The spatial end.</param>
    public sealed record Line(Point3d Start, Point3d End) : SheetBeadEdge;

    /// <summary>A continuous chain of cubic Bézier crease segments.</summary>
    /// <param name="Controls">The ordered controls, sharing one endpoint between consecutive four-control spans.</param>
    public sealed record CubicChain(ImmutableArray<Point3d> Controls) : SheetBeadEdge;
}

/// <summary>The circular arc and linear sweep supporting a bead face.</summary>
/// <param name="Start">The arc's first endpoint.</param>
/// <param name="Midpoint">A point between the arc's endpoints along the arc.</param>
/// <param name="End">The arc's final endpoint.</param>
/// <param name="Sweep">The vector along which the arc is swept.</param>
public readonly record struct SheetBeadExtrusion(Point3d Start, Point3d Midpoint, Point3d End, Vector3d Sweep);

/// <summary>A spatial face in one of the formed bead's skins.</summary>
/// <param name="Id">The face's position in the bead.</param>
/// <param name="Boundary">Ordered edges traversed about the outward side.</param>
/// <param name="Extrusion">The exact circular extrusion support, or null for a planar face.</param>
/// <param name="Probe">A point on the face.</param>
/// <param name="Outward">A direction away from material at the probe.</param>
public sealed record SheetBeadFormFace(SheetBeadFaceId Id, ImmutableArray<SheetBeadEdge> Boundary,
    SheetBeadExtrusion? Extrusion, Point3d Probe, Vector3d Outward);

/// <summary>The two formed skins and the opening they leave in the original panel faces.</summary>
/// <param name="Opening">The four clockwise corners in developed flat coordinates.</param>
/// <param name="Center">The opening's center in developed flat coordinates.</param>
/// <param name="Faces">The two skins' 26 spatial faces in construction order.</param>
public sealed record SheetBeadForm(ImmutableArray<Point2d> Opening, Point2d Center, ImmutableArray<SheetBeadFormFace> Faces);
