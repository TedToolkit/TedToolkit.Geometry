// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts merge_faces in solidcore-ops/src/stitch.rs.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Merges adjacent faces across removable boundaries and simplifies redundant vertices.</summary>
    /// <param name="record">The portable body in its original edge order.</param>
    /// <param name="keepEdges">Edge IDs in the input record that must remain.</param>
    /// <param name="cancellationToken">Cancels face and boundary reconstruction.</param>
    /// <returns>A portable body with the remaining faces, trims, and radial edge occurrences.</returns>
    /// <exception cref="ArgumentOutOfRangeException">A retained edge index is outside the original record.</exception>
    /// <exception cref="InvalidOperationException">No faces remain, or the edit would open a manifold solid.</exception>
    public static BrepRecord MergeFaces(BrepRecord record, ReadOnlySpan<BrepEdgeId> keepEdges = default,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var body = BrepConverter.ToKernel(record);
        var result = body.RemoveRedundantTopology(keepEdges, cancellationToken: cancellationToken);
        if (result.Faces.IsEmpty || body.IsManifoldSolid && !result.IsManifoldSolid)
            throw new InvalidOperationException("Face merging must retain faces and preserve a manifold solid.");
        return ReferenceEquals(result, body) ? record : BrepConverter.ToRecordWithRadialUses(result);
    }
}
