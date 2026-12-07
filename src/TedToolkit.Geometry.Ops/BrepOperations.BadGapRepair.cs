// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts edge and isolated vertex repairs in solidcore-ops/src/heal.rs::repair_bad_gaps.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Repairs a gap at one affine edge or one isolated vertex of a planar solid.</summary>
    /// <param name="record">The portable body in its current topology order.</param>
    /// <param name="maximumGap">The finite positive upper limit on the repair gap or vertex movement, in model units.</param>
    /// <param name="cancellationToken">Cancels the gap and clearance proofs.</param>
    /// <returns>The portable body and the repair decision in the input topology order.</returns>
    /// <remarks>Edge repair changes local tolerance zones. Isolated vertex repair changes its position or
    /// tolerance. Every curve, surface, and topology ID is retained. On refusal or when all gaps are covered,
    /// the input record is returned.</remarks>
    /// <exception cref="ArgumentNullException">The record is null.</exception>
    /// <exception cref="ArgumentException">The record is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException"><paramref name="maximumGap"/> is invalid.</exception>
    /// <exception cref="OperationCanceledException">The repair was canceled.</exception>
    public static (BrepRecord Body, BrepBadGapRepairReport Report) RepairBadGaps(BrepRecord record, double maximumGap,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(record);
        cancellationToken.ThrowIfCancellationRequested();
        var (body, report) = BrepConverter.ToKernel(record).RepairBadGaps(maximumGap, cancellationToken);
        if (!report.Kept)
            return (record, report);
        if (report.Vertex is { } vertex)
        {
            var original = record.Vertices[vertex.Index];
            var repaired = body.GetVertex(vertex);
            var updated = report.MovedDistance.HasValue ? original with { Point = Write(repaired.Point) }
                : original with { Tolerance = repaired.Tolerance };
            return (record with
            {
                Vertices = record.Vertices.SetItem(vertex.Index, updated),
            }, report);
        }
        if (report.Edge is not { } edge)
            return (record, report);

        var source = record.Edges[edge.Index];
        var start = source.StartVertex!.Value;
        var end = source.EndVertex!.Value;
        // The kernel keeps these IDs. Updating just their zones preserves the authored wire representations.
        var vertices = record.Vertices.SetItem(start, record.Vertices[start] with { Tolerance = body.GetVertex(new(start)).Tolerance })
            .SetItem(end, record.Vertices[end] with { Tolerance = body.GetVertex(new(end)).Tolerance });
        return (record with
        {
            Vertices = vertices,
            Edges = record.Edges.SetItem(edge.Index, source with { Tolerance = body.GetEdge(edge).Tolerance }),
        }, report);
    }
}
