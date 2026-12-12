// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts sweep/topology_sweep/engine.rs::move_back_faces and topology/topology_traverser.rs::collect_faces.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private readonly record struct SweepPrimaryUse(BrepEdgeUseReference Occurrence, BrepFaceUse Side);

    // These orders are captured from HCR scene copying and graph edits. The current managed
    // edge IDs and ordinary shell arrays have a different order, even on the uncut box.
    private bool TryReadSweepBackOrder(ReadOnlySpan<BrepEdgeId> silhouettes, IReadOnlyList<SweepPrimaryUse> primary,
        IReadOnlyList<BrepEdgeId[]> faceEdges, IReadOnlyList<BrepFaceId[]> incidentFaces,
        Vector3d direction, out BrepFaceId[] backs, CancellationToken cancellationToken)
    {
        backs = [];
        var edgeMarks = new bool[_edges.Length];
        var faceMarks = new bool[_faces.Length];
        var pending = new Stack<BrepFaceId>();
        var onStack = new bool[_faces.Length];
        var collected = new List<BrepFaceId>();
        foreach (var silhouette in silhouettes)
            edgeMarks[silhouette.Index] = true;

        // Source revisits the silhouette list from its head after each connected component.
        while (true)
        {
            BrepFaceId? next = null;
            foreach (var silhouette in silhouettes)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var use = primary[silhouette.Index];
                if (!TryGetEdgeUseBinormal(use.Occurrence, GetEdge(silhouette).Interval.Midpoint,
                        use.Side, out var frame, projectWhenTrimMissing: true))
                    return false;
                var seed = frame.Binormal.Dot(direction) >= 0 ? use.Side.Face : ReadRadialSector(use.Occurrence, use.Side).Opposite?.Face;
                if (seed is not { } face)
                    return false;
                if (!faceMarks[face.Index])
                {
                    next = face;
                    break;
                }
            }
            if (next is not { } start)
                break;

            Push(start);
            while (pending.TryPop(out var face))
            {
                cancellationToken.ThrowIfCancellationRequested();
                onStack[face.Index] = false;
                if (faceMarks[face.Index])
                    continue;
                faceMarks[face.Index] = true;
                collected.Add(face);
                foreach (var edge in faceEdges[face.Index])
                {
                    if (edgeMarks[edge.Index])
                        continue;
                    edgeMarks[edge.Index] = true;
                    foreach (var other in incidentFaces[edge.Index])
                        if (!faceMarks[other.Index] && !onStack[other.Index])
                            Push(other);
                }
            }
        }

        backs = [.. collected];
        return true;

        void Push(BrepFaceId face)
        {
            onStack[face.Index] = true;
            pending.Push(face);
        }
    }

    private bool TryReadHeldSweepSilhouettes(ReadOnlySpan<BrepEdgeId> outline, out BrepEdgeId[] newestFirst)
    {
        var held = new (BrepEdgeId Edge, int Rank)[outline.Length];
        var ranks = new HashSet<int>();
        for (var i = 0; i < outline.Length; i++)
        {
            var id = outline[i];
            if (GetEdge(id).HeldEdgeOrder is not { OriginalOrder: >= 0 } source || !ranks.Add(source.OriginalOrder))
            {
                newestFirst = [];
                return false;
            }
            held[i] = (id, source.OriginalOrder);
        }

        // For planar whole-body sweeps with held scene edge ranks, this is the HCR existing
        // edge classification pass followed by Hcr::silhouette_edges' newest-first read.
        newestFirst = [.. held.OrderByDescending(item => item.Rank).Select(item => item.Edge)];
        return true;
    }
}
