// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/trim.rs::remove_ring_groove. See NOTICE.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Restores the shaft or bore wall across a selected annular groove.</summary>
    /// <param name="body">The source solid record.</param>
    /// <param name="faces">All distinct groove faces in the source record.</param>
    /// <param name="cancellationToken">Cancels conversion, recognition, and solid validation.</param>
    /// <returns>The restored solid and its history in canonical record order, or null when its groove cannot be closed.</returns>
    /// <remarks>Supports square grooves on a common shaft or bore support, square shaft grooves between intersecting supports,
    /// and V and round grooves on cylindrical shafts. History records a merged origin for a common support and keeps separate
    /// origins for intersecting supports. New seams and join circles have empty origin lists.</remarks>
    /// <inheritdoc cref="Brep.RemoveRingGroove" path="/exception"/>
    public static BrepHistoryResult? RemoveRingGroove(BrepRecord body, ReadOnlySpan<BrepFaceId> faces,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var source = BrepConverter.ToKernel(body, validateTopology: true);
        if (source.RemoveRingGrooveWithSources(faces, cancellationToken) is not { } restored)
            return null;

        var part = BrepConverter.ToRecordWithRadialUses(restored.Body).CreateCanonicalPart();
        ImmutableArray<BrepFaceHistory> faceHistory = [.. part.SourceFaces.Select(index =>
        {
            var origins = restored.FaceSources[index];
            return new BrepFaceHistory([.. origins.Select(face => BrepHistoryFaceOrigin.Face(0, face))],
                origins.Length > 1 ? BrepHistoryChange.Merged : BrepHistoryChange.Kept);
        })];
        var edges = part.SourceEdges.Select(index => restored.EdgeSources[index]).ToArray();
        return new(part.Record, BuildSingleOperandHistory(part.Record, faceHistory, edges));
    }
}
