// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the translation branch of solidcore-ops/src/swept_volume.rs for portable records.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Unites the swept volumes of successive straight and circular tool moves.</summary>
    /// <param name="body">The original tool. Circular moves require a capped circular cylinder.</param>
    /// <param name="path">A nonempty sequence of moves in world coordinates.</param>
    /// <param name="cancellationToken">Cancels classification, union and boundary checks.</param>
    /// <returns>A new solid with the swept boundary and radial edge uses.</returns>
    /// <seealso cref="Brep.SweptVolumeAlong"/>
    public static BrepRecord SweptVolumeAlong(BrepRecord body, ReadOnlySpan<SweptVolumeMove> path,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(body);
        cancellationToken.ThrowIfCancellationRequested();
        var source = BrepConverter.ToKernel(body, validateTopology: true);
        var result = source.SweptVolumeAlong(path, cancellationToken);
        cancellationToken.ThrowIfCancellationRequested();
        return BrepConverter.ToRecordWithRadialUses(result);
    }

    /// <summary>Constructs the solid swept by translating a convex polyhedron or a capped circular cylinder.</summary>
    /// <param name="body">One outward solid. A circular cylinder must move perpendicular to its axis.</param>
    /// <param name="displacement">The finite, nonzero displacement in model coordinates.</param>
    /// <param name="cancellationToken">Cancels validation, classification and boundary assembly.</param>
    /// <returns>A new closed solid with radial uses and distinct swept walls.</returns>
    /// <seealso cref="Brep.SweptVolume"/>
    public static BrepRecord SweptVolume(BrepRecord body, Vector3d displacement,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(body);
        cancellationToken.ThrowIfCancellationRequested();
        var source = BrepConverter.ToKernel(body, validateTopology: true);
        var solid = source.SweptVolume(displacement, cancellationToken);
        cancellationToken.ThrowIfCancellationRequested();
        return BrepConverter.ToRecordWithRadialUses(solid);
    }
}
