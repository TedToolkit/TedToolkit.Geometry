// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the seam run-on and tangent chain selection in SolidCore's fillet executive.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private readonly record struct ChamferWedge(BrepEdgeId Edge, BrepFaceId First, BrepFaceId Second, ChamferSize Size,
        double Wedge, bool BetweenPlanes);

    private List<BrepEdgeId>?[] IndexChamferVertices(CancellationToken cancellationToken)
    {
        var adjacent = new List<BrepEdgeId>?[Vertices.Length];
        for (var i = 0; i < Edges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var (start, end) = (Edges[i].StartVertex, Edges[i].EndVertex);
            if (start is { } first)
                (adjacent[first.Index] ??= []).Add(new(i));
            if (end is { } last && last != start)
                (adjacent[last.Index] ??= []).Add(new(i));
        }
        return adjacent;
    }

    private bool TryFindChamferSeamContinuation(ChamferWedge source, BrepVertexId vertex, List<BrepEdgeId>?[] adjacent,
        double tangency, out BrepEdgeId continuation)
    {
        continuation = default;
        if (adjacent[vertex.Index] is not { Count: 3 } incident)
            return false;
        var foundSeam = false;
        BrepEdgeId? next = null;
        foreach (var id in incident)
        {
            if (id == source.Edge)
                continue;
            var uses = GetRadialEdgeUses(id);
            if (uses.Length != 2)
                return false;
            var (a, b) = (uses[0].Face, uses[1].Face);
            if (a == b && (a == source.First || a == source.Second))
                foundSeam = true;
            else if (a == source.First && b == source.Second || a == source.Second && b == source.First)
                next = id;
        }
        if (!foundSeam || next is not { } candidate ||
            !TryGetEdgeTurn(source.Edge, candidate, vertex, out var turn) || turn >= tangency)
            return false;
        continuation = candidate;
        return true;
    }

    private int[] BuildChamferChains(List<ChamferWedge> entries, Dictionary<BrepEdgeId, int> picks, List<BrepEdgeId>?[] adjacent,
        double tangency, CancellationToken cancellationToken)
    {
        var chains = Enumerable.Range(0, entries.Count).ToArray();
        var convexities = new Dictionary<(BrepEdgeId Edge, BrepVertexId Vertex), bool?>();
        for (var i = 0; i < entries.Count; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var item = entries[i];
            var edge = GetEdge(item.Edge);
            if (edge.StartVertex != edge.EndVertex)
            {
                JoinAt(i, item, edge.StartVertex);
                JoinAt(i, item, edge.EndVertex);
            }
        }
        for (var i = 0; i < chains.Length; i++)
            chains[i] = Root(i);
        return chains;

        void JoinAt(int index, ChamferWedge item, BrepVertexId? endpoint)
        {
            if (endpoint is not { } vertex || adjacent[vertex.Index] is not { } incident)
                return;
            foreach (var id in incident)
            {
                if (!picks.TryGetValue(id, out var otherIndex) || otherIndex <= index || Root(index) == Root(otherIndex))
                    continue;
                var other = entries[otherIndex];
                if (item.First != other.First && item.First != other.Second && item.Second != other.First && item.Second != other.Second ||
                    !TryGetEdgeTurn(item.Edge, id, vertex, out var turn) || turn >= tangency)
                    continue;
                if (TryFindChamferSeamContinuation(item, vertex, adjacent, tangency, out var across) && across == id ||
                    Convexity(item.Edge, vertex) is { } side && Convexity(id, vertex) == side)
                    chains[Root(otherIndex)] = Root(index);
            }
        }

        int Root(int index)
        {
            while (chains[index] != index)
            {
                chains[index] = chains[chains[index]];
                index = chains[index];
            }
            return index;
        }

        bool? Convexity(BrepEdgeId edge, BrepVertexId vertex)
        {
            if (!convexities.TryGetValue((edge, vertex), out var value))
            {
                value = GetEdgeConvexityAtVertex(edge, vertex, tangency);
                convexities.Add((edge, vertex), value);
            }
            return value;
        }
    }
}
