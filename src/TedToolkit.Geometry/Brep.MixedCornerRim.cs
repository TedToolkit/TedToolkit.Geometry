// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the edge join and support drop in SolidCore's blend/fillet_corner/p3.rs::create_corner_patch_3x2_with.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal (Brep Body, Dictionary<BrepEdgeId, BrepEdgeId> Edges)? TryCombineMixedCornerRim(
        BrepEdgeId extendedEdge, BrepEdgeId originalEdge, BrepVertexId joint, double tolerance,
        CancellationToken cancellationToken)
    {
        var extended = GetEdge(extendedEdge);
        var original = GetEdge(originalEdge);
        var a = GetRadialEdgeUses(extendedEdge);
        var b = GetRadialEdgeUses(originalEdge);
        if (a.Length != 1 || b.Length != 1 || a[0].Face != b[0].Face || a[0].LoopIndex != b[0].LoopIndex ||
            extended.MassAttribute != original.MassAttribute || GetVertex(joint).MassAttribute.HasValue)
            return null;
        for (var i = 0; i < _edges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (i != extendedEdge.Index && i != originalEdge.Index &&
                (_edges[i].StartVertex == joint || _edges[i].EndVertex == joint))
                return null;
        }
        foreach (var shell in _shells)
            if (shell.Vertex == joint || shell.WireEdges.Contains(extendedEdge) || shell.WireEdges.Contains(originalEdge))
                return null;
        foreach (var loop in _loops)
        {
            if (loop.Vertex == joint)
                return null;
            for (var i = 0; i < loop.TrimCount; i++)
                if (loop.GetTrim(i).SingularVertex == joint)
                    return null;
        }

        var startJoin = extended.StartVertex == joint;
        var originalStart = original.StartVertex == joint;
        var far = originalStart ? original.EndVertex : original.StartVertex;
        var start = startJoin ? far : extended.StartVertex;
        var end = startJoin ? extended.EndVertex : far;
        if (start is not { } from || end is not { } to || from == to ||
            BrepCurveGeometry.ReadExactAffineSpline(extended.Curve, extended.Interval) is not { } first ||
            BrepCurveGeometry.ReadExactAffineSpline(original.Curve, original.Interval) is not { } second ||
            first.JoinWith(second, startJoin ? CurveEnd.Start : CurveEnd.End, originalStart ? CurveEnd.Start : CurveEnd.End,
                tolerance) is not { } spatial)
            return null;

        var endpointGap = Math.Max(spatial.Evaluate(spatial.DomainStart).OffsetFrom(GetVertex(from).Point).Length,
            spatial.Evaluate(spatial.DomainEnd).OffsetFrom(GetVertex(to).Point).Length);
        if (!(endpointGap <= tolerance))
            return null;
        var joined = new BrepEdge(spatial, new(spatial.DomainStart, spatial.DomainEnd), from, to)
        {
            MassAttribute = extended.MassAttribute,
            Tolerance = Math.Max(endpointGap, Math.Max(extended.Tolerance, original.Tolerance)),
        };
        var face = GetFace(a[0].Face);
        var loopId = face.Loops[a[0].LoopIndex];
        var surface = face.Surface;
        BSplineCurve parameters;
        if (ReadPlane(face) is { } plane)
            parameters = ProjectControlBoundary(joined, plane, surface.ActiveSurfaceBounds, extendedEdge);
        else
        {
            var drops = surface.DropCurve(spatial, SurfaceCurveDropBranchSelection.Closest, tolerance,
                joined.Interval, null, true, cancellationToken);
            if (drops.Length != 1)
                return null;
            parameters = drops[0].Trace.ParameterCurve;
        }
        if (!spatial.TryBoundLiftGap(parameters, surface, out var gap, joined.Interval,
                resolution: tolerance, sufficientBound: tolerance, cancellationToken: cancellationToken) || gap > tolerance ||
            JoinLoopTrims(GetLoop(loopId), face, joint, extendedEdge, originalEdge, joined, parameters) is not { } replacement)
            return null;

        var edges = (BrepEdge[])_edges.Clone();
        var loops = (BrepLoop[])_loops.Clone();
        edges[extendedEdge.Index] = joined with { Tolerance = Math.Max(joined.Tolerance, gap) };
        loops[loopId.Index] = replacement;
        var edit = CompactRedundantEdit(edges, loops, _faces, null, [a[0].Face], [extendedEdge, originalEdge]);
        return edit.Body.Edges.Length == _edges.Length - 1 && edit.Body.Vertices.Length == _vertices.Length - 1
            ? (edit.Body, edit.Edges)
            : null;
    }
}
