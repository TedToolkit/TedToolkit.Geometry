// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// The held loop heads come from the source face and wall constructor pairs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private SweepLoopHeads[]? ReadBoxSweepLoopHeads(Brep result, BrepEdgeId[] outline, bool[] front, bool[] back,
        Vector3d displacement, CancellationToken cancellationToken)
    {
        if (ReadBoxSweepSourceSeed() is not { } source)
            return null;
        var heads = new SweepLoopHeads[result._faces.Length];
        var destination = 0;
        for (var i = 0; i < front.Length; i++)
            if (front[i] && !PlaceSourceHead(i, translate: false))
                return null;
        for (var i = 0; i < back.Length; i++)
            if (back[i] && !PlaceSourceHead(i, translate: true))
                return null;

        foreach (var profile in outline)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var carrier = GetEdge(profile);
            var reversed = carrier.RayTraversalIsReversed;
            // edge_sweep_higher first uses the profile opposite its native carrier.
            if (!PlaceHead(carrier, startAtEnd: !reversed, translate: false))
                return null;
        }
        return destination == heads.Length ? heads : null;

        bool PlaceSourceHead(int index, bool translate)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var first = source.FaceTrims[index][0];
            var trim = GetLoop(GetFace(first.Face).Loops[first.LoopIndex]).GetTrim(first.TrimIndex);
            return trim.Edge is { } edge && PlaceHead(GetEdge(edge), trim.IsReversed, translate);
        }

        bool PlaceHead(BrepEdge edge, bool startAtEnd, bool translate)
        {
            if (edge.StartVertex is not { } start || edge.EndVertex is not { } end || destination >= heads.Length)
                return false;
            var from = GetVertex(startAtEnd ? end : start).Point;
            var to = GetVertex(startAtEnd ? start : end).Point;
            if (translate)
            {
                from = from.Along(displacement, 1);
                to = to.Along(displacement, 1);
            }
            var face = result._faces[destination];
            if (face.Loops is not [var id])
                return false;

            // A split of the head edge changes the mate's vertex use. For that case
            // the caller must retain the coedge identity, rather than do this match.
            foreach (var trim in result.GetLoop(id).Edges)
            {
                var candidate = result.GetEdge(trim.Edge);
                if (candidate.StartVertex is not { } a || candidate.EndVertex is not { } b)
                    continue;
                var p = result.GetVertex(a).Point;
                var q = result.GetVertex(b).Point;
                if (p == from && q == to || p == to && q == from)
                {
                    heads[destination++] = p == from ? new(a, b) : new(b, a);
                    return true;
                }
            }
            return false;
        }
    }
}
