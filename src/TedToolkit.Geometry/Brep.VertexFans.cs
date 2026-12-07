// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the radial fan walk in topology/brep/vertex_fans.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Separates the disjoint face fans meeting at a vertex.</summary>
    /// <param name="vertex">The vertex in this snapshot.</param>
    /// <param name="created">The appended vertex IDs in the returned snapshot, in fan order.</param>
    /// <param name="cancellationToken">Cancels the topology traversal.</param>
    /// <returns>The split snapshot, or this snapshot when there is nothing to separate.</returns>
    /// <remarks>The first fan encountered in face traversal keeps the input vertex. Each new vertex has the same point
    /// and tolerance. A vertex used by a wire, a point loop, or a singular trim is left intact. Fans sharing a spatial
    /// edge also remain intact.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The vertex is outside this snapshot.</exception>
    /// <exception cref="InvalidOperationException">The incident loops or radial uses are inconsistent.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public Brep SplitVertexByFans(BrepVertexId vertex, out IReadOnlyList<BrepVertexId> created,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if ((uint)vertex.Index >= (uint)_vertices.Length)
            throw new ArgumentOutOfRangeException(nameof(vertex));
        created = [];
        if (!TryReadFanStarts(vertex, cancellationToken, out var starts))
            return this;

        var fanOf = new Dictionary<BrepEdgeId, int>();
        var fanCount = 0;
        foreach (var start in starts)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (fanOf.ContainsKey(start.Edge))
                continue;

            var fan = new HashSet<BrepEdgeId>();
            var current = start;
            var remaining = starts.Count;
            do
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (remaining-- == 0 || ReadEndpoint(current.Edge, current.Reversed) != vertex)
                    throw new InvalidOperationException("The radial walk does not close at the specified vertex.");

                var loop = GetLoop(GetFace(current.Use.Face).Loops[current.Use.LoopIndex]);
                var preceding = (current.Use.TrimIndex + (current.Side.IsReversed ? 1 : loop.TrimCount - 1)) % loop.TrimCount;
                var incoming = loop.GetTrim(preceding);
                var reverseIncoming = incoming.IsReversed != current.Side.IsReversed;
                if (incoming.Edge is not { } incomingEdge ||
                    ReadEndpoint(incomingEdge, !reverseIncoming) != vertex)
                    throw new InvalidOperationException("The previous loop occurrence does not end at the specified vertex.");

                fan.Add(current.Edge);
                fan.Add(incomingEdge);
                var adjacent = ReadRadialSector(new(current.Use.Face, current.Use.LoopIndex, preceding, incoming.IsReversed), current.Side);
                if (adjacent.Opposite is not { } radial)
                    throw new InvalidOperationException("A loop occurrence has no radial neighbor.");

                // A radial use traverses the incoming spatial edge in the opposite direction.
                current = (radial, adjacent.Side, incomingEdge, !reverseIncoming);
            } while (current != start);

            foreach (var edge in fan)
                if (!fanOf.TryAdd(edge, fanCount))
                    return this;
            fanCount++;
        }
        if (fanCount < 2)
            return this;

        var vertices = new BrepVertex[_vertices.Length + fanCount - 1];
        _vertices.CopyTo(vertices, 0);
        var ids = new BrepVertexId[fanCount - 1];
        var original = GetVertex(vertex);
        for (var i = 0; i < ids.Length; i++)
        {
            ids[i] = new(_vertices.Length + i);
            vertices[ids[i].Index] = new(original.Point) { Tolerance = original.Tolerance };
        }

        var edges = (BrepEdge[])_edges.Clone();
        foreach (var (edgeId, fan) in fanOf)
        {
            if (fan == 0)
                continue;
            var edge = edges[edgeId.Index];
            var replacement = ids[fan - 1];
            edges[edgeId.Index] = edge with
            {
                StartVertex = edge.StartVertex == vertex ? replacement : edge.StartVertex,
                EndVertex = edge.EndVertex == vertex ? replacement : edge.EndVertex,
            };
        }

        created = Array.AsReadOnly(ids);
        return new(vertices, edges, _loops, _faces, _shells, _regions, _authoredRadialUses, tolerance: Tolerance);
    }

    /// <summary>Joins the uses of two coincident vertices that share no edge.</summary>
    /// <param name="survivor">The vertex whose point, tolerance, and attributes are kept.</param>
    /// <param name="other">The vertex to remove.</param>
    /// <param name="body">The resulting snapshot, or this snapshot on refusal.</param>
    /// <param name="joinedVertex">The survivor's ID in the resulting snapshot on success.</param>
    /// <param name="cancellationToken">Cancels the topology traversal.</param>
    /// <returns>True if the vertices are distinct, share no edge, and are within the greater of their two tolerances.</returns>
    /// <remarks>Deleting a vertex compacts the vertex IDs. Face, edge, loop, shell and region IDs stay in place.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">A vertex is outside this snapshot.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public bool TryJoinVertexFans(BrepVertexId survivor, BrepVertexId other, out Brep body, out BrepVertexId joinedVertex,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if ((uint)survivor.Index >= (uint)_vertices.Length)
            throw new ArgumentOutOfRangeException(nameof(survivor));
        if ((uint)other.Index >= (uint)_vertices.Length)
            throw new ArgumentOutOfRangeException(nameof(other));
        body = this;
        joinedVertex = default;
        var a = GetVertex(survivor);
        var b = GetVertex(other);
        if (survivor == other || !(a.Point.OffsetFrom(b.Point).Length <= Math.Max(a.Tolerance, b.Tolerance)))
            return false;

        var edges = new BrepEdge[_edges.Length];
        for (var i = 0; i < edges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edge = _edges[i];
            if (edge.StartVertex == survivor && edge.EndVertex == other || edge.StartVertex == other && edge.EndVertex == survivor)
                return false;
            edges[i] = edge with { StartVertex = Remap(edge.StartVertex), EndVertex = Remap(edge.EndVertex) };
        }

        var loops = (BrepLoop[])_loops.Clone();
        for (var i = 0; i < loops.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var loop = loops[i];
            var vertex = Remap(loop.Vertex);
            BrepTrim[]? changed = null;
            for (var j = 0; j < loop.TrimCount; j++)
            {
                var trim = loop.GetTrim(j);
                var singular = Remap(trim.SingularVertex);
                if (singular == trim.SingularVertex)
                    continue;
                changed ??= Enumerable.Range(0, loop.TrimCount).Select(loop.GetTrim).ToArray();
                changed[j] = trim with { SingularVertex = singular };
            }
            if (changed is not null || vertex != loop.Vertex)
                loops[i] = new(changed ?? [], vertex);
        }

        var shells = (BrepShell[])_shells.Clone();
        for (var i = 0; i < shells.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var shell = shells[i];
            var vertex = Remap(shell.Vertex);
            if (vertex != shell.Vertex)
                shells[i] = new(shell.Region, shell.Faces.ToArray(), shell.WireEdges.ToArray(), vertex);
        }

        BrepVertex[] vertices = [.. _vertices.AsSpan(0, other.Index), .. _vertices.AsSpan(other.Index + 1)];
        joinedVertex = Remap(survivor)!.Value;
        body = new(vertices, edges, loops, _faces, shells, _regions, _authoredRadialUses, tolerance: Tolerance);
        return true;

        BrepVertexId? Remap(BrepVertexId? old)
        {
            if (old is not { } id)
                return null;
            if (id == other)
                id = survivor;
            return id.Index > other.Index ? new(id.Index - 1) : id;
        }
    }

    private BrepVertexId? ReadEndpoint(BrepEdgeId edge, bool reversed) =>
        reversed ? GetEdge(edge).EndVertex : GetEdge(edge).StartVertex;

    private bool TryReadFanStarts(BrepVertexId vertex, CancellationToken cancellationToken,
        out List<(BrepEdgeUseReference Use, BrepFaceUse Side, BrepEdgeId Edge, bool Reversed)> starts)
    {
        starts = [];
        for (var i = 0; i < _edges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edge = _edges[i];
            if ((edge.StartVertex == vertex || edge.EndVertex == vertex) && GetRadialEdgeUses(new(i)).IsEmpty)
                return false;
        }
        foreach (var shell in _shells)
            if (shell.Vertex == vertex)
                return false;

        for (var faceIndex = 0; faceIndex < _faces.Length; faceIndex++)
        {
            var face = _faces[faceIndex];
            BrepFaceId faceId = new(faceIndex);
            for (var j = 0; j < face.Loops.Length; j++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var loop = GetLoop(face.Loops[j]);
                if (loop.Vertex == vertex)
                    return false;
                for (var step = 0; step < loop.TrimCount; step++)
                {
                    var k = face.FirstSideIsReversed ? loop.TrimCount - 1 - step : step;
                    var trim = loop.GetTrim(k);
                    if (trim.SingularVertex == vertex)
                        return false;
                    if (trim.Edge is not { } edge)
                        continue;
                    var use = new BrepEdgeUseReference(faceId, j, k, trim.IsReversed);
                    var reversed = trim.IsReversed != face.FirstSideIsReversed;
                    if (ReadEndpoint(edge, reversed) == vertex)
                        starts.Add((use, new(faceId, face.FirstSideIsReversed), edge, reversed));
                    if (ReadEndpoint(edge, !reversed) == vertex)
                        starts.Add((use, new(faceId, !face.FirstSideIsReversed), edge, !reversed));
                }
            }
        }

        return true;
    }
}

