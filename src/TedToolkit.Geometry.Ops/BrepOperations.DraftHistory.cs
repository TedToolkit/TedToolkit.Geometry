// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts local edit history in solidcore-ops/src/history.rs.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Drafts a flat on a trimmed cylinder and reports the source faces and edges.</summary>
    /// <inheritdoc cref="DraftFaces(BrepRecord, ReadOnlySpan{BrepFaceId}, SurfaceDraftRecord, double?, CancellationToken)" path="/param"/>
    /// <returns>The drafted solid and its history in result record order.</returns>
    /// <remarks>The cylinder rim route certifies correspondence, including the neutral chord. When the cut creates an edge, its origin list is empty.</remarks>
    /// <exception cref="NotSupportedException">The draft uses a boundary construction without certified lineage.</exception>
    public static BrepHistoryResult DraftFacesWithHistory(BrepRecord body, ReadOnlySpan<BrepFaceId> faces,
        SurfaceDraftRecord draft, double? tolerance = null, CancellationToken cancellationToken = default)
    {
        var source = BrepConverter.ToKernel(body);
        var (moved, faceSources, edgeSources) = source.DraftFacesWithLineage(faces, SurfaceConverter.ToKernel(draft),
            tolerance, cancellationToken);
        var record = BrepConverter.ToRecordWithRadialUses(moved);
        var selected = faces.ToArray().ToHashSet();
        var descendants = faceSources.SelectMany(origins => origins).ToLookup(index => index);
        ImmutableArray<BrepFaceHistory> history = [..faceSources.Select(origins => new BrepFaceHistory(
            [..origins.Select(index => BrepHistoryFaceOrigin.Face(0, index))], origins.Length switch
            {
                0 => BrepHistoryChange.Generated,
                > 1 => BrepHistoryChange.Merged,
                _ when descendants[origins[0]].Count() > 1 => BrepHistoryChange.Split,
                _ => selected.Contains(new(origins[0])) ? BrepHistoryChange.Modified : BrepHistoryChange.Kept,
            }))];
        return new(record, BuildSingleOperandHistory(record, history, edgeSources));
    }
}
