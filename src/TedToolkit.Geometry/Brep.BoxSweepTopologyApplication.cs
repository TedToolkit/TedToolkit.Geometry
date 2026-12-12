// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts topology/edgeuse/p1.rs::radial and the corresponding paired ring order.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    // The boxed sweep produces one exterior sheet shell and at most one occurrence of
    // each straight edge per face. Bind the source coedges to the identical result
    // geometry before attempting to use the source shell and radial walks.
    private Brep? ApplyBoxSweepTopology(BoxSweepStageOrder stage, CancellationToken cancellationToken,
        out Dictionary<BrepVertexId, BrepVertexId> vertices, out Dictionary<BrepEdgeId, BrepEdgeId> edges)
    {
        vertices = [];
        edges = [];
        if (_regions is not [{ IsExterior: true }] || _shells is not [var shell] ||
            shell.Vertex.HasValue || !shell.WireEdges.IsEmpty || _faces.Length != stage.Faces.Length ||
            _vertices.Length != stage.LiveVertices.Length || _edges.Length != stage.Boundary.EdgeCount ||
            !stage.ShellMembers.ToHashSet().SetEquals(shell.Faces.ToArray()))
            return null;

        var byPoint = new Dictionary<Point3d, BrepVertexId>(_vertices.Length);
        for (var i = 0; i < _vertices.Length; i++)
            if (!byPoint.TryAdd(_vertices[i].Point, new(i)))
                return null;
        foreach (var id in stage.LiveVertices)
            if (!byPoint.TryGetValue(stage.SplitBody.GetVertex(id).Point, out var placed) || !vertices.TryAdd(id, placed))
                return null;
        if (vertices.Values.Distinct().Count() != _vertices.Length)
            return null;

        var byEnds = new Dictionary<(int, int), BrepEdgeId>(_edges.Length);
        for (var i = 0; i < _edges.Length; i++)
        {
            var edge = _edges[i];
            if (edge.StartVertex is not { } start || edge.EndVertex is not { } end || !byEnds.TryAdd(Ends(start, end), new(i)))
                return null;
        }

        var radial = new BrepEdgeUseReference[]?[_edges.Length];
        foreach (var sourceId in stage.Boundary.ReadEdges())
        {
            cancellationToken.ThrowIfCancellationRequested();
            var (sourceStart, sourceEnd) = stage.Boundary.ReadEdgeEnds(sourceId);
            var start = vertices[sourceStart];
            var end = vertices[sourceEnd];
            if (!byEnds.Remove(Ends(start, end), out var id))
                return null;
            edges.Add(sourceId, id);
            var pairUses = stage.Boundary.ReadEdgeUses(sourceId);
            var occurrences = GetRadialEdgeUses(id);
            if (pairUses.Length != 2 * occurrences.Length)
                return null;

            var sameCarrier = GetEdge(id).StartVertex == start;
            var sameCycleOrder = sameCarrier == stage.Boundary.IsSame(pairUses[0]);
            var cycle = new BrepEdgeUseReference[occurrences.Length];
            var consumed = new bool[cycle.Length];
            for (var pair = 0; pair < cycle.Length; pair++)
            {
                var side = stage.Boundary.ReadFaceUse(pairUses[2 * pair]);
                var at = -1;
                for (var i = 0; i < occurrences.Length; i++)
                {
                    if (occurrences[i].Face != side.Face)
                        continue;
                    if (at >= 0 || consumed[i])
                        return null;
                    at = i;
                }
                if (at < 0)
                    return null;
                consumed[at] = true;
                cycle[sameCycleOrder ? pair : cycle.Length - 1 - pair] = occurrences[at];
            }
            radial[id.Index] = cycle;
        }

        var traced = new Brep(_vertices, _edges, _loops, _faces, [new(shell.Region, [.. stage.ShellMembers])], _regions,
            radial, tolerance: Tolerance);
        return traced.ReanchorAuthoredRadialUses(cancellationToken);

        static (int, int) Ends(BrepVertexId a, BrepVertexId b) => a.Index < b.Index ? (a.Index, b.Index) : (b.Index, a.Index);
    }
}
