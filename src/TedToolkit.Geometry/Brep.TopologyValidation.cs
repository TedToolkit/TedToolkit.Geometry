// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts reference and incidence checks from topology/brep/validation/pointers.rs and topology/integrity.rs.

namespace TedToolkit.Geometry;

/// <summary>The kind of entity referenced by a topology diagnostic.</summary>
public enum BrepTopologyEntity
{
    /// <summary>The whole body.</summary>
    Body,
    /// <summary>A model-space vertex.</summary>
    Vertex,
    /// <summary>A spatial edge.</summary>
    Edge,
    /// <summary>A face loop.</summary>
    Loop,
    /// <summary>A trimmed support.</summary>
    Face,
    /// <summary>A shell of face sides, wires or a point.</summary>
    Shell,
    /// <summary>A region of space.</summary>
    Region,
}

/// <summary>A failed structural condition of a boundary representation.</summary>
public enum BrepTopologyIssueKind
{
    /// <summary>A required ID is missing or outside the snapshot.</summary>
    InvalidReference,
    /// <summary>An entity is missing a required owner or is listed by incompatible owners.</summary>
    InvalidOwnership,
    /// <summary>A loop does not close at matching vertex IDs.</summary>
    OpenLoop,
    /// <summary>An entity has inconsistent stored topology or an invalid point, curve, interval or tolerance.</summary>
    InvalidDefinition,
    /// <summary>The exterior region is missing or out of order.</summary>
    InvalidExteriorRegion,
    /// <summary>A bounded region's outer shell lacks a mate in another region.</summary>
    OpenRegion,
    /// <summary>A region cannot be reached from the exterior through opposite face sides.</summary>
    DisconnectedRegion,
    /// <summary>An authored radial cycle disagrees with the references in its face loops.</summary>
    InvalidRadialOrder,
    /// <summary>The first face side in a shell has no edge loop from which to start traversal.</summary>
    MissingShellBoundary,
    /// <summary>One connected component does not contain all faces of a face shell or all edges of a wire shell.</summary>
    DisconnectedShell,
}

/// <summary>A structural issue located at an entity in the snapshot.</summary>
/// <param name="Kind">The failed structural condition.</param>
/// <param name="Entity">The entity on which the condition failed.</param>
/// <param name="Index">The entity's zero-based ID, or zero for the body.</param>
public readonly record struct BrepTopologyIssue(BrepTopologyIssueKind Kind, BrepTopologyEntity Entity, int Index);

public sealed partial class Brep
{
    /// <summary>Checks the references, ownership, and connectivity of the managed topology.</summary>
    /// <param name="cancellationToken">Cancels the entity and region scans.</param>
    /// <returns>Structural issues in entity order.</returns>
    /// <remarks>Loop and shell connectivity use vertex IDs. Opposite face sides connect their owning regions.
    /// This scan does not measure gaps, loop winding, or spatial containment.</remarks>
    /// <exception cref="OperationCanceledException">The check was canceled.</exception>
    public BrepTopologyIssue[] CheckTopology(CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var issues = new List<BrepTopologyIssue>();
        if (!IsTolerance(Tolerance))
            issues.Add(new(BrepTopologyIssueKind.InvalidDefinition, BrepTopologyEntity.Body, 0));
        if (_regions.Length == 0 || !_regions[0].IsExterior || _regions.Skip(1).Any(region => region.IsExterior))
            issues.Add(new(BrepTopologyIssueKind.InvalidExteriorRegion, BrepTopologyEntity.Body, 0));
        if (_authoredRadialUses is { } authoredCycles && authoredCycles.Length != _edges.Length)
            issues.Add(new(BrepTopologyIssueKind.InvalidRadialOrder, BrepTopologyEntity.Body, 0));

        var vertexUsed = new bool[_vertices.Length];
        var validEdges = new bool[_edges.Length];
        for (var i = 0; i < _edges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edge = _edges[i];
            var valid = MarkVertex(edge.StartVertex) & MarkVertex(edge.EndVertex);
            if (!valid)
                issues.Add(new(BrepTopologyIssueKind.InvalidReference, BrepTopologyEntity.Edge, i));
            validEdges[i] = valid;
            if (edge.Curve is not { } curve || !IsTolerance(edge.Tolerance) ||
                !(double.IsFinite(edge.Interval.Min) && double.IsFinite(edge.Interval.Max) &&
                    curve.DomainStart <= edge.Interval.Min && edge.Interval.Min < edge.Interval.Max &&
                    edge.Interval.Max <= curve.DomainEnd))
                issues.Add(new(BrepTopologyIssueKind.InvalidDefinition, BrepTopologyEntity.Edge, i));
        }

        var loopOwnership = new int[_loops.Length];
        var faceOccurrences = new List<BrepEdgeUseReference>?[_edges.Length];
        for (var i = 0; i < _faces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var face = _faces[i];
            for (var j = 0; j < face.Loops.Length; j++)
            {
                var loop = face.Loops[j].Index;
                if ((uint)loop >= _loops.Length)
                {
                    issues.Add(new(BrepTopologyIssueKind.InvalidReference, BrepTopologyEntity.Face, i));
                    continue;
                }
                loopOwnership[loop]++;
                CheckLoop(loop, new(i), j);
            }
        }
        for (var i = 0; i < loopOwnership.Length; i++)
            if (loopOwnership[i] != 1)
                issues.Add(new(BrepTopologyIssueKind.InvalidOwnership, BrepTopologyEntity.Loop, i));

        var shellOwnership = new int[_shells.Length];
        for (var i = 0; i < _regions.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            foreach (var id in _regions[i].Shells)
            {
                if ((uint)id.Index >= _shells.Length)
                {
                    issues.Add(new(BrepTopologyIssueKind.InvalidReference, BrepTopologyEntity.Region, i));
                    continue;
                }
                shellOwnership[id.Index]++;
                if (_shells[id.Index].Region.Index != i)
                    issues.Add(new(BrepTopologyIssueKind.InvalidOwnership, BrepTopologyEntity.Region, i));
            }
        }

        var sides = new (int Forward, int Reverse)[_faces.Length];
        Array.Fill(sides, (-1, -1));
        var wireCount = new int[_edges.Length];
        for (var i = 0; i < _shells.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var shell = _shells[i];
            if ((uint)shell.Region.Index >= _regions.Length)
                issues.Add(new(BrepTopologyIssueKind.InvalidReference, BrepTopologyEntity.Shell, i));
            var hasBoundary = !shell.Faces.IsEmpty || !shell.WireEdges.IsEmpty;
            if (shellOwnership[i] != 1 || hasBoundary == shell.Vertex.HasValue)
                issues.Add(new(BrepTopologyIssueKind.InvalidOwnership, BrepTopologyEntity.Shell, i));
            if (shell.Vertex is { } vertex)
            {
                if ((uint)vertex.Index >= _vertices.Length)
                    issues.Add(new(BrepTopologyIssueKind.InvalidReference, BrepTopologyEntity.Shell, i));
                else
                {
                    if (vertexUsed[vertex.Index])
                        issues.Add(new(BrepTopologyIssueKind.InvalidOwnership, BrepTopologyEntity.Shell, i));
                    vertexUsed[vertex.Index] = true;
                }
            }
            foreach (var face in shell.Faces)
            {
                if ((uint)face.Face.Index >= _faces.Length)
                {
                    issues.Add(new(BrepTopologyIssueKind.InvalidReference, BrepTopologyEntity.Shell, i));
                    continue;
                }
                ref var owner = ref (face.IsReversed ? ref sides[face.Face.Index].Reverse : ref sides[face.Face.Index].Forward);
                if (owner >= 0)
                    issues.Add(new(BrepTopologyIssueKind.InvalidOwnership, BrepTopologyEntity.Face, face.Face.Index));
                owner = i;
            }
            foreach (var wire in shell.WireEdges)
            {
                if ((uint)wire.Index >= _edges.Length)
                    issues.Add(new(BrepTopologyIssueKind.InvalidReference, BrepTopologyEntity.Shell, i));
                else
                    wireCount[wire.Index]++;
            }
        }
        for (var i = 0; i < sides.Length; i++)
            if (sides[i].Forward < 0 || sides[i].Reverse < 0)
                issues.Add(new(BrepTopologyIssueKind.InvalidOwnership, BrepTopologyEntity.Face, i));

        for (var i = 0; i < _edges.Length; i++)
        {
            var uses = faceOccurrences[i];
            if (uses is null ? wireCount[i] != 1 : wireCount[i] != 0)
                issues.Add(new(BrepTopologyIssueKind.InvalidOwnership, BrepTopologyEntity.Edge, i));
            if (_authoredRadialUses is not { } cycles || i >= cycles.Length || cycles[i] is not { } authored)
                continue;
            var missing = uses?.ToHashSet() ?? [];
            if (authored.Any(use => !missing.Remove(use)) || missing.Count != 0)
                issues.Add(new(BrepTopologyIssueKind.InvalidRadialOrder, BrepTopologyEntity.Edge, i));
        }
        for (var i = 0; i < _vertices.Length; i++)
        {
            if (!vertexUsed[i])
                issues.Add(new(BrepTopologyIssueKind.InvalidOwnership, BrepTopologyEntity.Vertex, i));
            if (!_vertices[i].Point.IsFinite || !IsTolerance(_vertices[i].Tolerance))
                issues.Add(new(BrepTopologyIssueKind.InvalidDefinition, BrepTopologyEntity.Vertex, i));
        }
        if (issues.Count == 0)
        {
            CheckShellConnectivity(faceOccurrences, issues, cancellationToken);
            CheckRegionConnectivity(sides, issues, cancellationToken);
        }
        return issues.ToArray();

        static bool IsTolerance(double value) => double.IsFinite(value) && value >= 0;

        bool MarkVertex(BrepVertexId? id)
        {
            if (id is not { } vertex || (uint)vertex.Index >= vertexUsed.Length)
                return false;
            vertexUsed[vertex.Index] = true;
            return true;
        }

        void CheckLoop(int index, BrepFaceId face, int position)
        {
            var loop = _loops[index];
            var cachedEdges = loop.Edges;
            if (loop.Vertex is { } vertex)
            {
                if (!cachedEdges.IsEmpty)
                    issues.Add(new(BrepTopologyIssueKind.InvalidDefinition, BrepTopologyEntity.Loop, index));
                if (!MarkVertex(vertex))
                    issues.Add(new(BrepTopologyIssueKind.InvalidReference, BrepTopologyEntity.Loop, index));
                for (var j = 0; j < loop.TrimCount; j++)
                {
                    var trim = loop.GetTrim(j);
                    if (trim.Edge.HasValue || trim.SingularVertex != vertex)
                        issues.Add(new(BrepTopologyIssueKind.InvalidOwnership, BrepTopologyEntity.Loop, index));
                }
                return;
            }
            if (loop.TrimCount == 0)
            {
                issues.Add(new(BrepTopologyIssueKind.InvalidDefinition, BrepTopologyEntity.Loop, index));
                return;
            }
            BrepVertexId? first = null;
            BrepVertexId? last = null;
            var canClose = true;
            var cacheMatches = true;
            var edgeCount = 0;
            for (var j = 0; j < loop.TrimCount; j++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var trim = loop.GetTrim(j);
                if (trim.Edge is { } cached)
                {
                    cacheMatches &= edgeCount < cachedEdges.Length && cachedEdges[edgeCount].Edge == cached &&
                        cachedEdges[edgeCount].IsReversed == trim.IsReversed;
                    edgeCount++;
                }
                var start = trim.SingularVertex;
                var end = start;
                if (trim.Edge is { } id && !trim.SingularVertex.HasValue && (uint)id.Index < validEdges.Length)
                {
                    (faceOccurrences[id.Index] ??= []).Add(new(face, position, j, trim.IsReversed));
                    var edge = _edges[id.Index];
                    (start, end) = trim.IsReversed ? (edge.EndVertex, edge.StartVertex) : (edge.StartVertex, edge.EndVertex);
                    canClose &= validEdges[id.Index];
                }
                else if (trim.Edge.HasValue || !MarkVertex(trim.SingularVertex))
                {
                    issues.Add(new(BrepTopologyIssueKind.InvalidReference, BrepTopologyEntity.Loop, index));
                    canClose = false;
                }
                if (j == 0)
                    first = start;
                else if (canClose && last != start)
                {
                    issues.Add(new(BrepTopologyIssueKind.OpenLoop, BrepTopologyEntity.Loop, index));
                    canClose = false;
                }
                last = end;
            }
            if (canClose && last != first)
                issues.Add(new(BrepTopologyIssueKind.OpenLoop, BrepTopologyEntity.Loop, index));
            if (!cacheMatches || edgeCount != cachedEdges.Length)
                issues.Add(new(BrepTopologyIssueKind.InvalidDefinition, BrepTopologyEntity.Loop, index));
        }
    }

    private void CheckRegionConnectivity((int Forward, int Reverse)[] sides, List<BrepTopologyIssue> issues,
        CancellationToken cancellationToken)
    {
        var adjacency = new List<int>?[_regions.Length];
        var shellClosed = new bool[_shells.Length];
        foreach (var (forward, reverse) in sides)
        {
            var a = _shells[forward].Region.Index;
            var b = _shells[reverse].Region.Index;
            if (a == b)
                continue;
            shellClosed[forward] = shellClosed[reverse] = true;
            (adjacency[a] ??= []).Add(b);
            (adjacency[b] ??= []).Add(a);
        }
        var visited = new bool[_regions.Length];
        var stack = new Stack<int>();
        visited[0] = true;
        stack.Push(0);
        while (stack.TryPop(out var current))
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (adjacency[current] is not { } neighbors)
                continue;
            foreach (var next in neighbors)
            {
                if (visited[next])
                    continue;
                visited[next] = true;
                stack.Push(next);
            }
        }
        for (var i = 1; i < _regions.Length; i++)
        {
            var shells = _regions[i].Shells;
            if (shells.IsEmpty || !shellClosed[shells[0].Index])
                issues.Add(new(BrepTopologyIssueKind.OpenRegion, BrepTopologyEntity.Region, i));
            if (!visited[i])
                issues.Add(new(BrepTopologyIssueKind.DisconnectedRegion, BrepTopologyEntity.Region, i));
        }
    }
}
