// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts topology/brep/validation/assert_valid/shell.rs and topology/topology_traverser.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private void CheckShellConnectivity(List<BrepEdgeUseReference>?[] faceOccurrences,
        List<BrepTopologyIssue> issues, CancellationToken cancellationToken)
    {
        // This pass follows the reference checks, so all referenced faces, edges and vertices exist.
        var boundaries = new BrepVertexId[]?[_faces.Length];
        var wireOwners = ReadWireVertexOwners(faceOccurrences, cancellationToken);
        for (var i = 0; i < _shells.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var shell = _shells[i];
            if (shell.Vertex.HasValue)
                continue;

            var faceCount = shell.Faces.Length;
            if (faceCount != 0)
            {
                var seed = _faces[shell.Faces[0].Face.Index];
                if (seed.Loops.IsEmpty || _loops[seed.Loops[0].Index].Edges.IsEmpty)
                {
                    issues.Add(new(BrepTopologyIssueKind.MissingShellBoundary, BrepTopologyEntity.Shell, i));
                    continue;
                }
            }

            if (faceCount + shell.WireEdges.Length == 0)
                continue;
            var components = ReadShellComponentRoots(shell, boundaries, cancellationToken);
            if (faceCount == 0)
            {
                foreach (var id in shell.WireEdges)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var edge = GetEdge(id);
                    if (wireOwners[edge.StartVertex!.Value.Index] == i && wireOwners[edge.EndVertex!.Value.Index] == i)
                        continue;
                    issues.Add(new(BrepTopologyIssueKind.InvalidOwnership, BrepTopologyEntity.Shell, i));
                    break;
                }
            }

            // Wire edges in a face shell can link faces. Native face-shell validity counts
            // reached face sides, so an embedded wire alone does not need to reach that seed.
            var checkedCount = faceCount == 0 ? components.Length : faceCount;
            var component = components[0];
            for (var j = 1; j < checkedCount; j++)
                if (components[j] != component)
                {
                    issues.Add(new(BrepTopologyIssueKind.DisconnectedShell, BrepTopologyEntity.Shell, i));
                    break;
                }

        }
    }

    private int[] ReadShellComponentRoots(BrepShell shell, BrepVertexId[]?[] boundaries, CancellationToken cancellationToken)
    {
        var faceCount = shell.Faces.Length;
        var components = new int[faceCount + shell.WireEdges.Length];
        Array.Fill(components, -1);
        var incident = new Dictionary<BrepVertexId, int>();
        for (var i = 0; i < faceCount; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var face = shell.Faces[i].Face.Index;
            foreach (var vertex in boundaries[face] ??= GetFaceBoundary(_faces[face]).Vertices)
                Join(i, vertex);
        }
        for (var i = 0; i < shell.WireEdges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edge = GetEdge(shell.WireEdges[i]);
            Join(faceCount + i, edge.StartVertex!.Value);
            Join(faceCount + i, edge.EndVertex!.Value);
        }
        var roots = new int[components.Length];
        for (var i = 0; i < roots.Length; i++)
            roots[i] = Find(i);
        return roots;

        int Find(int member)
        {
            while (components[member] >= 0)
            {
                var parent = components[member];
                if (components[parent] >= 0)
                    components[member] = components[parent];
                member = parent;
            }
            return member;
        }

        void Join(int member, BrepVertexId vertex)
        {
            if (incident.TryAdd(vertex, member))
                return;
            var a = Find(member);
            var b = Find(incident[vertex]);
            if (a == b)
                return;
            if (components[a] > components[b])
                (a, b) = (b, a);
            components[a] += components[b];
            components[b] = a;
        }
    }

    private int[] ReadWireVertexOwners(List<BrepEdgeUseReference>?[] faceOccurrences, CancellationToken cancellationToken)
    {
        if (!_shells.Any(shell => shell.Faces.IsEmpty && !shell.WireEdges.IsEmpty))
            return [];

        const int unused = -1;
        const int mixed = -2;
        var owners = new int[_vertices.Length];
        Array.Fill(owners, unused);
        for (var i = 0; i < _edges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (faceOccurrences[i] is null)
                continue;
            var edge = _edges[i];
            owners[edge.StartVertex!.Value.Index] = mixed;
            owners[edge.EndVertex!.Value.Index] = mixed;
        }
        for (var i = 0; i < _shells.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            foreach (var id in _shells[i].WireEdges)
            {
                var edge = _edges[id.Index];
                Add(edge.StartVertex!.Value, i);
                Add(edge.EndVertex!.Value, i);
            }
        }
        return owners;

        void Add(BrepVertexId vertex, int shell)
        {
            ref var owner = ref owners[vertex.Index];
            owner = owner == unused || owner == shell ? shell : mixed;
        }
    }
}
