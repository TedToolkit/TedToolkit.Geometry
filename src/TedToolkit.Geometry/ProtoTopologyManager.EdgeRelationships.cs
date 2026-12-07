// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts relate_coincident_pf, forget_proto_edge, and overlap transfer during combine_proto_edge.

using System.Runtime.InteropServices;

namespace TedToolkit.Geometry;

internal sealed partial class ProtoTopologyManager
{
    private readonly List<CoincidentFace> _coincidentFaces = [];
    private readonly Dictionary<ProtoEdgeId, List<ProtoFaceId>> _edgeFaces = [];
    private readonly Dictionary<ProtoEdgeId, List<ProtoEdgeId>> _overlappingEdges = [];

    internal ProtoFaceId AddCoincidentFace((Brep Body, BrepFaceId Face) first, (Brep Body, BrepFaceId Face) second)
    {
        _ = first.Body.GetFace(first.Face);
        _ = second.Body.GetFace(second.Face);
        var id = new ProtoFaceId(_coincidentFaces.Count);
        _coincidentFaces.Add(new(first, second));
        return id;
    }

    internal (Brep Body, BrepFaceId Face) GetCoincidentFace(ProtoFaceId id, bool first) =>
        first ? _coincidentFaces[id.Index].First : _coincidentFaces[id.Index].Second;

    internal ReadOnlySpan<ProtoEdgeId> GetCoincidentEdges(ProtoFaceId id) =>
        CollectionsMarshal.AsSpan(_coincidentFaces[id.Index].Edges);

    internal ReadOnlySpan<ProtoEdgeId> GetOverlappingEdges(ProtoEdgeId id)
    {
        _ = GetEdge(id);
        return _overlappingEdges.TryGetValue(id, out var edges) ? CollectionsMarshal.AsSpan(edges) : [];
    }

    internal ProtoEdgeId[] GetOverlappingEdgeGroup(ProtoEdgeId id, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        _ = GetEdge(id);
        var group = new List<ProtoEdgeId>();
        var visited = new HashSet<ProtoEdgeId>();
        // Start at the immediate overlaps. A reciprocal link can bring the starting edge into the group.
        AppendNeighbors(id);
        for (var i = 0; i < group.Count; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            AppendNeighbors(group[i]);
        }
        return group.ToArray();

        void AppendNeighbors(ProtoEdgeId edge)
        {
            if (!_overlappingEdges.TryGetValue(edge, out var neighbors))
                return;
            foreach (var other in neighbors)
                if (visited.Add(other))
                    group.Add(other);
        }
    }

    internal void RelateCoincidentFace(ProtoEdgeId edge, ProtoFaceId face)
    {
        _ = GetEdge(edge);
        var item = _coincidentFaces[face.Index];
        AddRelationship(_edgeFaces, edge, face);
        if (!item.Edges.Contains(edge))
            item.Edges.Add(edge);
    }

    internal void RelateOverlappingEdges(ProtoEdgeId first, ProtoEdgeId second)
    {
        _ = GetEdge(first);
        _ = GetEdge(second);
        if (first == second)
            return;
        AddRelationship(_overlappingEdges, first, second);
        AddRelationship(_overlappingEdges, second, first);
    }

    private void CopyEdgeRelationships(ProtoEdgeId source, ProtoEdgeId target)
    {
        CopyCoincidentFaces(source, target);
        if (_overlappingEdges.TryGetValue(source, out var overlaps))
            foreach (var edge in overlaps)
                RelateOverlappingEdges(target, edge);
    }

    private void CopyCoincidentFaces(ProtoEdgeId source, ProtoEdgeId target)
    {
        if (_edgeFaces.TryGetValue(source, out var faces))
            foreach (var face in faces)
                RelateCoincidentFace(target, face);
    }

    private void DetachEdgeRelationships(ProtoEdgeId id)
    {
        if (_edgeFaces.Remove(id, out var faces))
            foreach (var face in faces)
                _coincidentFaces[face.Index].Edges.Remove(id);
        if (_overlappingEdges.Remove(id, out var edges))
            foreach (var other in edges)
            {
                var reverse = _overlappingEdges[other];
                reverse.Remove(id);
                if (reverse.Count == 0)
                    _overlappingEdges.Remove(other);
            }
    }

    private static void AddRelationship<T>(Dictionary<ProtoEdgeId, List<T>> relationships, ProtoEdgeId edge, T other)
    {
        if (!relationships.TryGetValue(edge, out var entries))
            relationships.Add(edge, entries = []);
        if (!entries.Contains(other))
            entries.Add(other);
    }

    private sealed record CoincidentFace((Brep Body, BrepFaceId Face) First, (Brep Body, BrepFaceId Face) Second)
    {
        internal List<ProtoEdgeId> Edges { get; } = [];
    }
}
