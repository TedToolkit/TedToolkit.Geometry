// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Retains the primary edge use read by topology/brep/validation/assert_valid/edge.rs::radial_order.

using static TedToolkit.Geometry.BrepStitcher;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private Brep PublishBoxSweepWithRadialStarts(BoxSweepStageOrder stage,
        IReadOnlyDictionary<BrepVertexId, BrepVertexId> placedVertices,
        IReadOnlyDictionary<BrepEdgeId, BrepEdgeId> placedEdges, Brep? detached, CancellationToken cancellationToken)
    {
        // Compose places the boxed topology first. The detached sheet contributes only its
        // own four lamina edges, so the boxed occurrence and vertex IDs still refer to it.
        var result = detached is null ? this : Compose([this, detached], preserveRadialOrder: true);
        var ordered = result.WithSweepRecordOrder(detached is null ? stage.Faces : [.. stage.Faces, new(_faces.Length)]);
        var starts = new NativeSweepRadialStart?[result._edges.Length];
        foreach (var (source, placed) in placedEdges)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var pair = stage.Boundary.ReadEdgeUses(source);
            var sourcePrimary = stage.Boundary.ReadFaceUse(pair[0]).Face;
            var uses = ordered.GetRadialEdgeUses(placed);
            BrepEdgeUseReference? primary = null;
            foreach (var occurrence in uses)
            {
                if (occurrence.Face != sourcePrimary)
                    continue;
                if (primary.HasValue)
                    return ordered;
                primary = occurrence;
            }
            if (primary is not { } head)
                return ordered;

            var sourceEnds = stage.Boundary.ReadEdgeEnds(source);
            if (!placedVertices.TryGetValue(sourceEnds.Start, out var start) || !placedVertices.TryGetValue(sourceEnds.End, out var end))
                return ordered;
            var carrier = ordered.GetEdge(placed);
            var forward = carrier.StartVertex == start && carrier.EndVertex == end;
            if (!forward && (carrier.StartVertex != end || carrier.EndVertex != start))
                return ordered;
            starts[placed.Index] = new(head, forward, forward == stage.Boundary.IsSame(pair[0]));
        }
        return ordered.WithNativeSweepRadialStarts(starts);
    }
}
