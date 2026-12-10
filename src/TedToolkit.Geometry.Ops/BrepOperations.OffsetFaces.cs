// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/offset.rs::offset_faces for portable records.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Cancels shared material between signed offset patches in a portable B-rep.</summary>
    /// <param name="body">The portable B-rep holding the offset patches.</param>
    /// <param name="patches">Selected face sides, in pair processing order, with their source identities.</param>
    /// <param name="tolerance">The optional modeling distance between 10⁻⁹ and 1.</param>
    /// <param name="cancellationToken">Cancels pair processing or construction.</param>
    /// <returns>The remaining sheet record and the source identity of each face.</returns>
    public static (BrepRecord Body, ImmutableArray<BrepFaceId> SourceFaces) CancelOppositePlanarPatches(BrepRecord body,
        ReadOnlySpan<PlanarOffsetPatch> patches, double? tolerance = null, CancellationToken cancellationToken = default)
    {
        var (remaining, sources) = BrepConverter.ToKernel(body).CancelOppositePlanarPatches(patches, tolerance, cancellationToken);
        return (BrepConverter.ToRecordWithRadialUses(remaining), sources);
    }

    /// <summary>Displaces and joins all boundary faces of a portable solid.</summary>
    /// <param name="body">The source solid in record form.</param>
    /// <param name="distance">The signed normal distance in model units. Positive expands the solid.</param>
    /// <param name="tolerance">The optional positive modeling tolerance.</param>
    /// <param name="cancellationToken">Cancels validation or construction.</param>
    /// <returns>The closed offset body in record form. A supported inset can contain separated solid components.</returns>
    /// <exception cref="BrepOffsetEmptyException">The inset consumed the entire solid.</exception>
    /// <seealso cref="Brep.OffsetSolid"/>
    public static BrepRecord OffsetSolid(BrepRecord body, double distance, double? tolerance = null,
        CancellationToken cancellationToken = default)
    {
        var offset = BrepConverter.ToKernel(body).OffsetSolid(distance, tolerance, cancellationToken);
        if (offset.Faces.IsEmpty)
            throw new BrepOffsetEmptyException();
        return BrepConverter.ToRecordWithRadialUses(offset);
    }

    /// <summary>Moves the selected boundary faces and rebuilds the adjacent faces of a portable solid.</summary>
    /// <param name="body">The source solid.</param>
    /// <param name="faces">Distinct face IDs in the source record.</param>
    /// <param name="distance">The signed normal distance, negative for an inward move.</param>
    /// <param name="tolerance">The optional positive modeling tolerance.</param>
    /// <param name="cancellationToken">Cancels clearance checks and construction.</param>
    /// <returns>A new solid record with the displaced faces.</returns>
    /// <exception cref="BrepOffsetPastSideException">A planar cap moves beyond the proved reach of its spherical side.</exception>
    /// <seealso cref="Brep.OffsetFaces"/>
    public static BrepRecord OffsetFaces(BrepRecord body, ReadOnlySpan<BrepFaceId> faces, double distance,
        double? tolerance = null, CancellationToken cancellationToken = default) =>
        BrepConverter.ToRecordWithRadialUses(BrepConverter.ToKernel(body).OffsetFaces(faces, distance, tolerance, cancellationToken));
}
