// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the isolated slit-loop cleanup in sweep/topology_sweep/regularize.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Replaces isolated inner slits by their two endpoint loops.</summary>
    /// <param name="cancellationToken">Cancels the loop scan and topology update.</param>
    /// <returns>The compacted snapshot, or this snapshot when every loop is retained.</returns>
    /// <remarks>A slit retraces one open edge on the same face. Ordinary holes, open cuts anchored in the outer loop, and
    /// edges incident to other faces are retained.
    /// The cleanup preserves other radial cycles and all independent wires.</remarks>
    /// <exception cref="OperationCanceledException">The operation was canceled.</exception>
    public Brep RemoveIsolatedInnerSlits(CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var wires = new HashSet<BrepEdgeId>();
        foreach (var shell in _shells)
            foreach (var wire in shell.WireEdges)
                wires.Add(wire);
        BrepFace[]? faces = null;
        var loopPositions = new Dictionary<BrepFaceId, int[]>();
        var pointLoops = new List<BrepLoop>();
        for (var i = 0; i < _faces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var id = new BrepFaceId(i);
            var face = _faces[i];
            List<(int Index, BrepVertexId First, BrepVertexId Last)>? removed = null;
            for (var j = 1; j < face.Loops.Length; j++)
                if (ReadIsolatedSlit(id, j, GetLoop(face.Loops[j]), wires) is { } slit)
                    (removed ??= []).Add((j, slit.First, slit.Last));
            if (removed is null)
                continue;
            var positions = new int[face.Loops.Length];
            var keep = new BrepLoopId[face.Loops.Length + removed.Count];
            var next = 0;
            var skipped = 0;
            for (var j = 0; j < positions.Length; j++)
            {
                if (skipped < removed.Count && removed[skipped].Index == j)
                {
                    positions[j] = -1;
                    skipped++;
                }
                else
                {
                    positions[j] = next;
                    keep[next++] = face.Loops[j];
                }
            }
            foreach (var (_, first, last) in removed)
            {
                keep[next++] = new(_loops.Length + pointLoops.Count);
                pointLoops.Add(new([], first));
                keep[next++] = new(_loops.Length + pointLoops.Count);
                pointLoops.Add(new([], last));
            }
            faces ??= (BrepFace[])_faces.Clone();
            faces[i] = face.WithLoops(keep);
            loopPositions.Add(id, positions);
        }
        if (faces is null)
            return this;

        BrepEdgeUseReference[]?[]? radial = null;
        if (_authoredRadialUses is not null)
        {
            radial = (BrepEdgeUseReference[]?[])_authoredRadialUses.Clone();
            for (var i = 0; i < radial.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (radial[i] is { } cycle)
                    radial[i] = cycle.Select(use => loopPositions.TryGetValue(use.Face, out var positions)
                            ? use with { LoopIndex = positions[use.LoopIndex] } : use)
                        .Where(use => use.LoopIndex >= 0).ToArray();
            }
        }
        var edited = new Brep(_vertices, _edges, [.. _loops, .. pointLoops], faces, _shells, _regions, radial, tolerance: Tolerance);
        var allFaces = new bool[faces.Length];
        Array.Fill(allFaces, true);
        return BrepStitcher.KeepFaces(edited, allFaces, keepRadialOrder: true).ReanchorAuthoredRadialUses(cancellationToken);
    }

    private (BrepVertexId First, BrepVertexId Last)? ReadIsolatedSlit(BrepFaceId face, int index, BrepLoop loop, HashSet<BrepEdgeId> wires)
    {
        if (loop.TrimCount != 2)
            return null;
        var a = loop.GetTrim(0);
        var b = loop.GetTrim(1);
        if (a.Edge is not { } id || b.Edge != id || a.IsReversed == b.IsReversed || wires.Contains(id))
            return null;
        var edge = GetEdge(id);
        if (edge.StartVertex is not { } start || edge.EndVertex is not { } end || start == end)
            return null;
        var occurrences = GetRadialEdgeUses(id);
        return occurrences.Length == 2 && occurrences[0].Face == face && occurrences[1].Face == face &&
            occurrences[0].LoopIndex == index && occurrences[1].LoopIndex == index ? (start, end) : null;
    }
}
