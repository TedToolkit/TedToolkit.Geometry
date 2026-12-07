// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/trim.rs and topology/brep/p5.rs::remove_faces_notified.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Removes selected faces and their exclusively used edges and vertices from a new snapshot.</summary>
    /// <param name="faces">From one to 100,000 distinct IDs from this snapshot.</param>
    /// <param name="cancellationToken">Cancels removal.</param>
    /// <returns>The compacted body. Openings join the regions on the deleted faces' two sides.</returns>
    /// <exception cref="ArgumentException">The selection is empty, too large, or contains repeated IDs.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A face ID is outside this snapshot.</exception>
    /// <exception cref="InvalidOperationException">No faces would remain.</exception>
    /// <exception cref="OperationCanceledException">The operation was canceled.</exception>
    public Brep RemoveFaces(ReadOnlySpan<BrepFaceId> faces, CancellationToken cancellationToken = default) =>
        RemoveFacesCore(faces, retainBoundary: false, out _, out _, out _, cancellationToken);

    internal Brep RemoveFacesWithMaps(ReadOnlySpan<BrepFaceId> faces, out Dictionary<BrepEdgeId, BrepEdgeId> edgeMap,
        out Dictionary<BrepVertexId, BrepVertexId> vertexMap, out bool[] keptFaces, CancellationToken cancellationToken = default) =>
        RemoveFacesCore(faces, retainBoundary: false, out edgeMap, out vertexMap, out keptFaces, cancellationToken);

    private Brep RemoveFacesCore(ReadOnlySpan<BrepFaceId> faces, bool retainBoundary,
        out Dictionary<BrepEdgeId, BrepEdgeId> edgeMap, out Dictionary<BrepVertexId, BrepVertexId> vertexMap,
        out bool[] keptFaces, CancellationToken cancellationToken, bool allowNoFaces = false)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (faces.Length is < 1 or > 100_000)
            throw new ArgumentException("Supply between one and 100,000 face IDs.", nameof(faces));
        var keep = new bool[_faces.Length];
        keptFaces = keep;
        Array.Fill(keep, true);
        foreach (var face in faces)
        {
            if ((uint)face.Index >= (uint)_faces.Length)
                throw new ArgumentOutOfRangeException(nameof(faces), "A face ID is outside this snapshot.");
            if (!keep[face.Index])
                throw new ArgumentException("A face ID was supplied more than once.", nameof(faces));
            keep[face.Index] = false;
        }
        if (!retainBoundary && !allowNoFaces && faces.Length == _faces.Length)
            throw new InvalidOperationException("At least one face must remain.");

        var parents = Enumerable.Range(0, _regions.Length).ToArray();
        var affected = new HashSet<int>();
        var firstUse = new Dictionary<BrepFaceId, int>();
        foreach (var shell in _shells)
        {
            cancellationToken.ThrowIfCancellationRequested();
            foreach (var use in shell.Faces)
            {
                if (keep[use.Face.Index])
                    continue;
                var region = shell.Region.Index;
                affected.Add(region);
                if (firstUse.TryAdd(use.Face, region))
                    continue;
                var a = Root(parents, firstUse[use.Face]);
                var b = Root(parents, region);
                if (_regions[b].IsExterior || !_regions[a].IsExterior && _regions[b].IsVoid)
                    (a, b) = (b, a);
                parents[b] = a;
            }
        }

        var working = this;
        if (retainBoundary)
        {
            if (!firstUse.TryGetValue(faces[0], out var owner))
                throw new InvalidOperationException("The face has no containing shell.");
            working = WithReleasedFaceBoundary(faces[0], keep, owner);
        }
        var compact = BrepStitcher.KeepFaces(working, keep, out edgeMap, out vertexMap, keepRadialOrder: true);
        var affectedRoots = affected.Select(region => Root(parents, region)).ToHashSet();
        var remaining = compact._shells.ToLookup(shell => Root(parents, shell.Region.Index));
        var shells = new List<BrepShell>();
        var regions = new List<BrepRegion>();
        for (var i = 0; i < _regions.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var region = _regions[i];
            if (parents[i] != i || !region.IsExterior && !remaining.Contains(i))
                continue;
            var regionId = new BrepRegionId(regions.Count);
            var start = shells.Count;
            if (affectedRoots.Contains(i))
                compact.AddConnectedShells(regionId, remaining[i], shells, cancellationToken);
            else
                foreach (var shell in remaining[i])
                    shells.Add(new(regionId, shell.Faces.ToArray(), shell.WireEdges.ToArray(), shell.Vertex));
            var members = new BrepShellId[shells.Count - start];
            for (var j = 0; j < members.Length; j++)
                members[j] = new(start + j);
            regions.Add(new(region.IsExterior, members, region.IsVoid));
        }
        return new Brep(compact._vertices, compact._edges, compact._loops, compact._faces, shells.ToArray(), regions.ToArray(),
            compact._authoredRadialUses, tolerance: Tolerance).ReanchorAuthoredRadialUses(cancellationToken);
    }

    private void AddConnectedShells(BrepRegionId region, IEnumerable<BrepShell> source, List<BrepShell> shells,
        CancellationToken cancellationToken)
    {
        var sides = new List<BrepFaceUse>();
        var wires = new List<BrepEdgeId>();
        foreach (var shell in source)
        {
            if (shell.Vertex is { } vertex)
                shells.Add(new(region, [], [], vertex));
            sides.AddRange(shell.Faces);
            wires.AddRange(shell.WireEdges);
        }

        var links = Enumerable.Range(0, sides.Count + wires.Count).ToArray();
        var atVertex = new Dictionary<BrepVertexId, int>();
        var boundaries = new Dictionary<BrepFaceId, BrepVertexId[]>();
        for (var i = 0; i < sides.Count; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var face = sides[i].Face;
            if (!boundaries.TryGetValue(face, out var vertices))
                boundaries.Add(face, vertices = GetFaceBoundary(GetFace(face)).Vertices);
            foreach (var vertex in vertices)
                Join(vertex, i);
        }
        for (var i = 0; i < wires.Count; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edge = GetEdge(wires[i]);
            Join(edge.StartVertex, sides.Count + i);
            Join(edge.EndVertex, sides.Count + i);
        }
        foreach (var component in Enumerable.Range(0, links.Length).GroupBy(member => Root(links, member)))
        {
            var facesInShell = component.Where(member => member < sides.Count).Select(member => sides[member]).ToArray();
            var wiresInShell = component.Where(member => member >= sides.Count).Select(member => wires[member - sides.Count]).ToArray();
            shells.Add(new(region, facesInShell, wiresInShell));
        }

        void Join(BrepVertexId? vertex, int member)
        {
            if (vertex is { } id && !atVertex.TryAdd(id, member))
                links[Root(links, member)] = Root(links, atVertex[id]);
        }
    }

    private static int Root(int[] links, int member)
    {
        while (links[member] != member)
        {
            links[member] = links[links[member]];
            member = links[member];
        }
        return member;
    }

    private Brep WithReleasedFaceBoundary(BrepFaceId id, bool[] keep, int owner)
    {
        var released = GetFaceBoundary(GetFace(id));
        var retainedEdges = new HashSet<BrepEdgeId>();
        var retainedVertices = new HashSet<BrepVertexId>();
        for (var i = 0; i < keep.Length; i++)
            if (keep[i])
            {
                var boundary = GetFaceBoundary(_faces[i]);
                retainedEdges.UnionWith(boundary.Edges);
                retainedVertices.UnionWith(boundary.Vertices);
            }
        foreach (var shell in _shells)
        {
            foreach (var wire in shell.WireEdges)
            {
                retainedEdges.Add(wire);
                AddEndpoints(wire);
            }
            if (shell.Vertex is { } vertex)
                retainedVertices.Add(vertex);
        }
        var wires = released.Edges.Where(edge => !retainedEdges.Contains(edge)).ToArray();
        foreach (var wire in wires)
            AddEndpoints(wire);

        var shells = _shells.ToList();
        var region = new BrepRegionId(owner);
        if (wires.Length > 0)
            shells.Add(new(region, [], wires));
        foreach (var vertex in released.Vertices)
            if (!retainedVertices.Contains(vertex))
                shells.Add(new(region, [], [], vertex));
        if (shells.Count == _shells.Length)
            return this;
        var regions = (BrepRegion[])_regions.Clone();
        var original = regions[owner];
        regions[owner] = new(original.IsExterior,
            [.. original.Shells, .. Enumerable.Range(_shells.Length, shells.Count - _shells.Length).Select(i => new BrepShellId(i))],
            original.IsVoid);
        return new(_vertices, _edges, _loops, _faces, [.. shells], regions, _authoredRadialUses, tolerance: Tolerance);

        void AddEndpoints(BrepEdgeId id)
        {
            var edge = GetEdge(id);
            if (edge.StartVertex is { } first)
                retainedVertices.Add(first);
            if (edge.EndVertex is { } last)
                retainedVertices.Add(last);
        }
    }
}
