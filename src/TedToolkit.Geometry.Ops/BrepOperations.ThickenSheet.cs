// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/offset.rs::thicken for immutable portable records.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Thickens a supported portable sheet into one solid.</summary>
    /// <param name="sheet">The source sheet record.</param>
    /// <param name="thickness">The signed distance in model units along the natural normal of a single face
    /// or along the first oriented sheet sides of a supported multi-face sheet.</param>
    /// <param name="symmetric">Whether the two skins lie half the distance on either side.</param>
    /// <param name="tolerance">The positive model-space tolerance, or the sheet's tolerance when positive.</param>
    /// <param name="cancellationToken">Cancels offset fitting and wall construction.</param>
    /// <returns>The solid's portable record.</returns>
    /// <remarks>A pair of perpendicular rectangular faces sharing one complete side can be thickened
    /// one-sided into their inside corner when the thickness fits both rectangles. A sheet with two
    /// rectangular legs tangent to a quarter-cylinder supports one-sided and symmetric thickening
    /// within the bend's available radius.</remarks>
    /// <exception cref="BrepOffsetRadiusCollapseException">An inward solid-forming offset collapses the supported bend.</exception>
    /// <seealso cref="Brep.ThickenSheet"/>
    public static BrepRecord ThickenSheet(BrepRecord sheet, double thickness, bool symmetric = false, double? tolerance = null,
        CancellationToken cancellationToken = default) =>
        BrepConverter.ToRecordWithRadialUses(BrepConverter.ToKernel(sheet)
            .ThickenSheet(thickness, symmetric, tolerance, cancellationToken));

    /// <summary>Checks the cavity clearance of a portable solid before an inward shell offset.</summary>
    /// <param name="body">The source solid.</param>
    /// <param name="wall">The finite positive inward wall thickness.</param>
    /// <param name="openFaces">Faces that will be removed from the shell opening.</param>
    /// <param name="cancellationToken">Cancels validation and the clearance search.</param>
    /// <returns>The certified witness or the reason no witness was reported.</returns>
    /// <seealso cref="Brep.CheckShellWallRoom"/>
    public static ShellWallRoomResult CheckShellWallRoom(BrepRecord body, double wall,
        ReadOnlySpan<BrepFaceId> openFaces = default, CancellationToken cancellationToken = default) =>
        BrepConverter.ToKernel(body).CheckShellWallRoom(wall, openFaces, cancellationToken);
}
