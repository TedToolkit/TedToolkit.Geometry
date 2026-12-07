// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts topology/brep/p3.rs::remove_slit_loops_where_solids_touch.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Removes retraced interior loops left by contact along edges of other faces.</summary>
    /// <param name="cancellationToken">Cancels loop detection, rewiring, or shell partition.</param>
    /// <returns>The edited snapshot, or this snapshot when no contact loop is found.</returns>
    /// <remarks>Every edge of a removed loop occurs twice in that loop and also belongs to a different
    /// face. The edit retains those spatial edges and splits shells whose face components separate.</remarks>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public Brep RemoveTouchingSolidSlitLoops(CancellationToken cancellationToken = default)
    {
        var edited = RemoveSharedSlitLoopUses(cancellationToken);
        return ReferenceEquals(edited, this) ? this : edited.SplitDisconnectedShells(cancellationToken);
    }

    private Brep RemoveSharedSlitLoopUses(CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var removed = new HashSet<(int Face, int Position)>();
        List<BrepEdgeUseReference>?[]? occurrences = null;
        for (var face = 0; face < _faces.Length; face++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var loops = _faces[face].Loops;
            for (var position = 1; position < loops.Length; position++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (ReadRetracedLoopEdges(GetLoop(loops[position])) is not { } edges)
                    continue;

                occurrences ??= WalkEdgeUses();
                // A loop detached earlier no longer supplies the other face for a later candidate.
                if (edges.All(edge => occurrences[edge.Index] is { } uses &&
                        uses.Any(use => use.Face.Index != face && !removed.Contains((use.Face.Index, use.LoopIndex)))))
                    removed.Add((face, position));
            }
        }
        return DetachContactLoops(removed, cancellationToken);
    }

    private Brep DetachContactLoops(HashSet<(int Face, int Position)> removed, CancellationToken cancellationToken)
    {
        if (removed.Count == 0)
            return this;
        var live = new bool[_loops.Length];
        var positions = new int[_faces.Length][];
        for (var face = 0; face < _faces.Length; face++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var old = _faces[face].Loops;
            var map = positions[face] = new int[old.Length];
            var next = 0;
            for (var i = 0; i < old.Length; i++)
            {
                if (removed.Contains((face, i)))
                    map[i] = -1;
                else
                {
                    live[old[i].Index] = true;
                    map[i] = next++;
                }
            }
        }

        var loopsById = new List<BrepLoop>();
        var remap = new BrepLoopId[_loops.Length];
        for (var i = 0; i < live.Length; i++)
            if (live[i])
            {
                remap[i] = new(loopsById.Count);
                loopsById.Add(_loops[i]);
            }
        var faces = (BrepFace[])_faces.Clone();
        for (var face = 0; face < faces.Length; face++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var old = faces[face].Loops.ToArray();
            var map = positions[face];
            var next = old.Where((_, i) => map[i] >= 0).Select(id => remap[id.Index]).ToArray();
            if (!old.SequenceEqual(next))
                faces[face] = faces[face].WithLoops(next);
        }

        BrepEdgeUseReference[]?[]? radial = null;
        if (_authoredRadialUses is not null)
        {
            radial = new BrepEdgeUseReference[]?[_edges.Length];
            for (var i = 0; i < radial.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (_authoredRadialUses[i] is { } cycle)
                    radial[i] = cycle.Select(use => use with { LoopIndex = positions[use.Face.Index][use.LoopIndex] })
                        .Where(use => use.LoopIndex >= 0).ToArray();
            }
        }
        return new Brep(_vertices, _edges, loopsById.ToArray(), faces, _shells, _regions, radial, tolerance: Tolerance)
            .ReanchorAuthoredRadialUses(cancellationToken);
    }

    private static BrepEdgeId[]? ReadRetracedLoopEdges(BrepLoop loop)
    {
        if (loop.TrimCount < 2 || loop.Edges.Length != loop.TrimCount || loop.TrimCount % 2 != 0)
            return null;
        var counts = new Dictionary<BrepEdgeId, int>();
        foreach (var use in loop.Edges)
            counts[use.Edge] = counts.GetValueOrDefault(use.Edge) + 1;
        return counts.Values.All(count => count == 2) ? counts.Keys.ToArray() : null;
    }

    private Brep DetachSectionSlitsWithIndependentGuides(IReadOnlySet<BrepFaceId> selectedFaces,
        Brep other, IReadOnlySet<BrepFaceId> otherSelected,
        IEnumerable<(BrepEdgeId Own, BrepEdgeId Peer, bool SharedGuide)> sections, CancellationToken cancellationToken)
    {
        var byEdge = sections.ToLookup(section => section.Own);
        var removed = new HashSet<(int Face, int Position)>();
        var peerLoops = new Dictionary<BrepLoopId, bool>();
        foreach (var id in selectedFaces)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var face = GetFace(id);
            for (var i = 1; i < face.Loops.Length; i++)
            {
                if (ReadRetracedLoopEdges(GetLoop(face.Loops[i])) is not { } edges ||
                    !edges.Any(edge => byEdge[edge].Any(section => !section.SharedGuide)) ||
                    !edges.All(edge => byEdge[edge].Any(section => HasOppositeBoundary(section.Peer))))
                    continue;
                removed.Add((id.Index, i));
            }
        }
        return DetachContactLoops(removed, cancellationToken);

        bool HasOppositeBoundary(BrepEdgeId edge)
        {
            foreach (var use in other.GetRadialEdgeUses(edge))
            {
                if (!otherSelected.Contains(use.Face))
                    continue;
                if (use.LoopIndex == 0)
                    return true;
                var loop = other.GetFace(use.Face).Loops[use.LoopIndex];
                if (!peerLoops.TryGetValue(loop, out var retraced))
                    peerLoops.Add(loop, retraced = ReadRetracedLoopEdges(other.GetLoop(loop)) is not null);
                if (!retraced)
                    return true;
            }
            return false;
        }
    }
}
