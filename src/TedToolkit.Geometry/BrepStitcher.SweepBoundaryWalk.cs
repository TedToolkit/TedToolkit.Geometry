// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts order maintenance in topology/{vertex,edge}.rs and topology/brep/{p5,p7}.rs.

namespace TedToolkit.Geometry;

public static partial class BrepStitcher
{
    // Created with the sweep's first generated face so subsequent edits keep the actual
    // append order. A stable coedge identity outlives changes to its face loop or trim index.
    internal sealed class SweepBoundaryWalk(SweepShellWalk shells)
    {
        private readonly Dictionary<BrepVertexId, List<int>> _vertices = [];
        private readonly Dictionary<BrepEdgeId, List<int>> _edges = [];
        private readonly Dictionary<int, Coedge> _coedges = [];
        private int _nextCoedge;

        internal void AddVertex(BrepVertexId vertex) => _vertices.Add(vertex, []);

        internal void AddEdge(BrepEdgeId edge) => _edges.Add(edge, []);

        internal (int First, int Second) AddFacePair(BrepEdgeId edge, (BrepVertexId Vertex, BrepFaceUse Side, bool Increasing) first,
            (BrepVertexId Vertex, BrepFaceUse Side, bool Increasing) second, bool preferPrimarySame = false)
        {
            var list = _edges[edge];
            if (first.Increasing == second.Increasing || !_vertices.ContainsKey(first.Vertex) || !_vertices.ContainsKey(second.Vertex))
                throw new InvalidOperationException("A source coedge pair must have two live, oppositely oriented uses.");
            var firstId = Add(first);
            var secondId = Add(second);
            var pair = (firstId, secondId);
            if (list.Count == 0 ? preferPrimarySame && !first.Increasing : _coedges[list[^1]].Increasing == first.Increasing)
                (firstId, secondId) = (secondId, firstId);
            list.Add(firstId);
            list.Add(secondId);
            return pair;

            int Add((BrepVertexId Vertex, BrepFaceUse Side, bool Increasing) use)
            {
                var id = _nextCoedge++;
                _coedges.Add(id, new(edge, use.Vertex, use.Side, use.Increasing));
                _vertices[use.Vertex].Add(id);
                return id;
            }
        }

        // Native MakeVertexSplitEdge leaves each original pair on the kept piece. The
        // second member's old vertex use changes owner to the new mate without moving
        // in the old vertex's list. At the new vertex the order is new-first, old-second.
        internal void SplitEdge(SweepBoundarySplit split)
        {
            var original = _edges[split.Previous];
            _edges.Remove(split.Previous);
            _edges.Add(split.Kept, original);
            var created = new List<int>(original.Count);
            _edges.Add(split.Created, created);
            var vertexUses = new List<int>(original.Count);
            _vertices.Add(split.NewVertex, vertexUses);

            for (var i = 0; i < original.Count; i += 2)
            {
                var first = original[i];
                var second = original[i + 1];
                var oldFirst = _coedges[first];
                var oldSecond = _coedges[second];
                var newFirst = _nextCoedge++;
                var newSecond = _nextCoedge++;
                _coedges[first] = oldFirst with { Edge = split.Kept };
                _coedges[second] = oldSecond with { Edge = split.Kept, Vertex = split.NewVertex };
                _coedges.Add(newFirst, oldFirst with { Edge = split.Created, Vertex = split.NewVertex });
                _coedges.Add(newSecond, oldSecond with { Edge = split.Created });
                created.Add(newFirst);
                created.Add(newSecond);
                vertexUses.Add(newFirst);
                vertexUses.Add(second);

                var oldVertexUses = _vertices[oldSecond.Vertex];
                var vertexOrder = oldVertexUses.IndexOf(second);
                if (vertexOrder < 0)
                    throw new InvalidOperationException("The split coedge must own a live vertex use.");
                oldVertexUses[vertexOrder] = newSecond;
            }
        }

        internal BrepEdgeId[] ReadVertexEdges(BrepVertexId vertex)
        {
            // vertex::edges walks vertex uses and deduplicates each edge at first encounter.
            return [.. _vertices[vertex].Select(use => _coedges[use].Edge).Distinct()];
        }

        internal int[] ReadEdgeUses(BrepEdgeId edge) => [.. _edges[edge]];
        internal BrepEdgeId[] ReadEdges() => [.. _edges.Keys];

        internal BrepFaceUse ReadFaceUse(int coedge) => _coedges[coedge].Side;
        internal bool IsSame(int coedge) => _coedges[coedge].Increasing;
        internal int EdgeCount => _edges.Count;

        internal (BrepVertexId Start, BrepVertexId End) ReadEdgeEnds(BrepEdgeId edge)
        {
            var ring = _edges[edge];
            var first = _coedges[ring[0]];
            var mate = _coedges[ring[1]];
            return first.Increasing ? (first.Vertex, mate.Vertex) : (mate.Vertex, first.Vertex);
        }

        internal void GlueVertices(BrepVertexId keep, BrepVertexId remove)
        {
            if (keep == remove)
                return;
            var survivor = _vertices[keep];
            var donor = _vertices[remove];
            shells.GlueAtVertices([.. survivor.Select(use => _coedges[use].Side)], [.. donor.Select(use => _coedges[use].Side)]);
            foreach (var use in donor)
                _coedges[use] = _coedges[use] with { Vertex = keep };
            survivor.AddRange(donor);
            _vertices.Remove(remove);
        }

        // Native radial selection is reevaluated on the survivor at each insertion, after any
        // preceding donor pair has moved. The selector also applies the coincident-sector rule.
        internal void GlueEdges(BrepEdgeId keep, BrepEdgeId remove, bool oppositeCarrierOrientation,
            Func<BrepEdgeId, int, int?> findSector, Func<BrepShellId, bool> isInnerShell)
        {
            if (keep == remove)
                return;
            var kept = _edges[keep];
            var moved = _edges[remove];
            if (kept.Count == 0 || moved.Count == 0 || (kept.Count & 1) != 0 || (moved.Count & 1) != 0)
                throw new InvalidOperationException("A source sheet edge requires a nonempty list of mated coedges.");
            for (var i = moved.Count - 2; i >= 0; i -= 2)
            {
                var first = moved[i];
                var second = moved[i + 1];
                var sector = findSector(keep, first) ?? kept[0];
                var at = kept.IndexOf(sector);
                if (at < 0)
                    throw new InvalidOperationException("The radial sector must belong to the kept edge.");

                var anchor = kept.Count == 2 ? 1 : RadialIndex(kept, at) == (at + 1) % kept.Count
                    ? at : RadialIndex(kept, at);
                moved.RemoveRange(i, 2);
                Move(first);
                Move(second);
                if (_coedges[kept[anchor]].Increasing == _coedges[first].Increasing)
                    (first, second) = (second, first);
                kept.Insert(anchor + 1, first);
                kept.Insert(anchor + 2, second);
            }
            _edges.Remove(remove);

            var traversed = new (BrepFaceUse Use, BrepFaceUse RadialPartner)[kept.Count];
            for (var i = 0; i < traversed.Length; i++)
                traversed[i] = (_coedges[kept[i]].Side, _coedges[kept[RadialIndex(kept, i)]].Side);
            shells.Glue(traversed, isInnerShell);

            void Move(int id)
            {
                var use = _coedges[id];
                _coedges[id] = use with { Edge = keep, Increasing = use.Increasing ^ oppositeCarrierOrientation };
            }
        }

        private int RadialIndex(List<int> ring, int index) =>
            (index + (_coedges[ring[index]].Increasing == _coedges[ring[0]].Increasing ? ring.Count - 1 : 1)) % ring.Count;

        private readonly record struct Coedge(BrepEdgeId Edge, BrepVertexId Vertex, BrepFaceUse Side, bool Increasing);
    }
}
