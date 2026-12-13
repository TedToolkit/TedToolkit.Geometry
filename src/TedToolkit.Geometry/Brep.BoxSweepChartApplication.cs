// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts topology/face/p1.rs::swap_uv_notifying and its two retained loop heads.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private readonly record struct SweepLoopHeads(BrepVertexId Same, BrepVertexId Opposite);

    // The inputs already carry the native shell order and authored radial sectors. The
    // heads are the retained vertices of the first coedge on each physical loop use.
    private Brep? ApplyBoxSweepChartOrder(BrepFaceId[] sourceFaceOrder, bool[] initialChartReversed,
        ReadOnlySpan<SweepLoopHeads> loopHeads, CancellationToken cancellationToken)
    {
        if (loopHeads.Length != _faces.Length ||
            !TryReadSweepChartSwaps(sourceFaceOrder, initialChartReversed, out var swaps, cancellationToken))
            return null;

        var flipped = (bool[])initialChartReversed.Clone();
        var nativeSwapped = new bool[_faces.Length];
        foreach (var face in swaps)
        {
            flipped[face.Index] = !flipped[face.Index];
            nativeSwapped[face.Index] = true;
        }
        if (ReadBoxSweepInitialPlanes(initialChartReversed, cancellationToken) is not { } prepared)
            return null;
        var oriented = swaps.Length == 0 ? prepared : BrepStitcher.FlipFaces(prepared, swaps);
        var faces = (BrepFace[])oriented._faces.Clone();
        var loops = (BrepLoop[])oriented._loops.Clone();
        var offset = new int[_faces.Length];
        var loopCount = new int[_faces.Length];

        foreach (var id in sourceFaceOrder)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var face = faces[id.Index];
            if (face.Loops is not [var loopId])
                return null;
            var loop = loops[loopId.Index];
            var head = loopHeads[id.Index];
            var anchor = nativeSwapped[id.Index] ? head.Opposite : head.Same;
            var position = -1;
            for (var ti = 0; ti < loop.TrimCount; ti++)
            {
                var trim = loop.GetTrim(ti);
                if (trim.Edge is not { } edgeId)
                    return null;
                var edge = GetEdge(edgeId);
                if ((trim.IsReversed ? edge.EndVertex : edge.StartVertex) != anchor)
                    continue;
                if (position >= 0)
                    return null;
                position = ti;
            }
            if (position < 0)
                return null;

            loopCount[id.Index] = loop.TrimCount;
            offset[id.Index] = position;
            if (position != 0)
            {
                var trims = new BrepTrim[loop.TrimCount];
                for (var ti = 0; ti < trims.Length; ti++)
                    trims[ti] = loop.GetTrim((position + ti) % trims.Length);
                loops[loopId.Index] = new(trims, loop.Vertex);
            }
            // Native swap_uv transfers the Same label to the new upward face use.
            faces[id.Index] = face.WithLoops([loopId], firstSideIsReversed: false);
        }

        var radial = new BrepEdgeUseReference[]?[_edges.Length];
        for (var index = 0; index < radial.Length; index++)
        {
            var old = GetRadialEdgeUses(new(index));
            var cycle = radial[index] = new BrepEdgeUseReference[old.Length];
            for (var i = 0; i < old.Length; i++)
            {
                var use = old[i];
                var face = use.Face.Index;
                var count = loopCount[face];
                var position = flipped[face] ? count - 1 - use.TrimIndex : use.TrimIndex;
                var mapped = (position - offset[face] + count) % count;
                cycle[i] = new(use.Face, use.LoopIndex, mapped, use.IsUpper ^ flipped[face]);
            }
        }
        var result = new Brep(_vertices, _edges, loops, faces, oriented._shells, _regions, radial, tolerance: Tolerance);
        return result.ReanchorAuthoredRadialUses(cancellationToken);
    }
}
