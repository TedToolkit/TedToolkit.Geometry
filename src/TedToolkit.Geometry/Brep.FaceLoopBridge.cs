// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the different-loop branch of topology/brep/p9.rs::make_edge_in_face_with_vu.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private (Brep Body, BrepEdgeId Edge, BrepFaceId? NewFace) BridgeFaceLoops(BrepFaceId id, BrepEdge section,
        BoundedUvCurve trim, FaceSectionSector start, FaceSectionSector end, CancellationToken cancellationToken)
    {
        var face = GetFace(id);
        var retained = Math.Min(start.Loop, end.Loop);
        var removed = Math.Max(start.Loop, end.Loop);
        var keptId = face.Loops[retained];
        var removedId = face.Loops[removed];
        var edge = new BrepEdgeId(_edges.Length);
        var oldToNewTrim = new int[]?[face.Loops.Length];
        var merged = new List<BrepTrim>();
        Append(start);
        var forward = merged.Count;
        merged.Add(new(edge, null, false, trim));
        Append(end);
        var backward = merged.Count;
        merged.Add(new(edge, null, true, trim));

        var loops = new BrepLoop[_loops.Length - 1];
        Array.Copy(_loops, loops, removedId.Index);
        Array.Copy(_loops, removedId.Index + 1, loops, removedId.Index, _loops.Length - removedId.Index - 1);
        loops[RelabelLoop(keptId).Index] = new(merged.ToArray());
        var faces = (BrepFace[])_faces.Clone();
        for (var i = 0; i < faces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var previous = faces[i].Loops;
            var next = new List<BrepLoopId>();
            foreach (var loop in previous)
                if (loop != removedId)
                    next.Add(RelabelLoop(loop));
            var relabeled = next.ToArray();
            if (!previous.SequenceEqual(relabeled))
                faces[i] = faces[i].WithLoops(relabeled);
        }

        BrepEdgeUseReference[]?[]? radial = null;
        if (_authoredRadialUses is not null)
        {
            radial = new BrepEdgeUseReference[]?[_edges.Length + 1];
            for (var i = 0; i < _authoredRadialUses.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (_authoredRadialUses[i] is { } cycle)
                    radial[i] = Array.ConvertAll(cycle, RemapUse);
            }
            radial[edge.Index] = [new(id, retained, forward, false), new(id, retained, backward, true)];
        }
        cancellationToken.ThrowIfCancellationRequested();
        return (new(_vertices, [.. _edges, section], loops, faces, _shells, _regions, radial, tolerance: Tolerance), edge, null);

        BrepLoopId RelabelLoop(BrepLoopId loop) => loop.Index > removedId.Index ? new(loop.Index - 1) : loop;

        void Append(FaceSectionSector sector)
        {
            var loop = GetLoop(face.Loops[sector.Loop]);
            var positions = new int[loop.TrimCount];
            for (var i = 0; i < loop.TrimCount; i++)
            {
                var index = (i + sector.Trim) % loop.TrimCount;
                positions[index] = merged.Count;
                merged.Add(loop.GetTrim(index));
            }
            oldToNewTrim[sector.Loop] = positions;
        }

        BrepEdgeUseReference RemapUse(BrepEdgeUseReference use)
        {
            if (use.Face != id)
                return use;
            return oldToNewTrim[use.LoopIndex] is { } positions
                ? use with { LoopIndex = retained, TrimIndex = positions[use.TrimIndex] }
                : use with { LoopIndex = use.LoopIndex > removed ? use.LoopIndex - 1 : use.LoopIndex };
        }
    }
}
