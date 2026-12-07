// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts offset/offset_executive/reach/opening.rs::{edge_box,box_gap,holds}.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private bool HoldsOpeningWallCrossing(BrepFaceId opening, BrepEdgeId edge, double reach, CancellationToken cancellationToken)
    {
        var source = GetEdge(edge);
        if (!ClearanceSearch.TryGetCurveBounds(source.Curve, source.Interval, out var rimBounds))
            return false;
        var clear = Math.BitIncrement(reach + Tolerance);
        foreach (var id in GetFaceEdgeIds(opening))
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (id == edge || IsShellBandSeam(opening, id))
                continue;

            var other = GetEdge(id);
            if (OnRim(other.StartVertex) || OnRim(other.EndVertex))
            {
                if (!ClearEndpoint(other.StartVertex) || !ClearEndpoint(other.EndVertex))
                    return false;
            }
            else if (!ClearanceSearch.TryGetCurveBounds(other.Curve, other.Interval, out var bounds) || !IsClear(bounds))
                return false;
        }
        return true;

        bool OnRim(BrepVertexId? end) => end.HasValue && (end == source.StartVertex || end == source.EndVertex);
        bool ClearEndpoint(BrepVertexId? end) => OnRim(end) || end is { } id && IsClear(new Bounds3d(GetVertex(id).Point));
        bool IsClear(Bounds3d bounds) => ClearanceSearch.LowerDistance(rimBounds, bounds, zone: 0) > clear;
    }
}
