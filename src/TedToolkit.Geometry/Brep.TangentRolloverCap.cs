// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the planar end-face replacement in blend/fillet_executive/p3.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private bool TryExtendTangentRolloverCap(BrepFaceId faceId, BSplineCurve section, BSplineCurve onCap, BrepVertexId corner,
        double tolerance, CancellationToken cancellationToken, [NotNullWhen(true)] out Brep? body,
        out BrepEdgeId installed, out BrepEdgeId[] detached, BrepEdgeId? continuation = null)
    {
        body = null;
        installed = default;
        detached = [];
        var face = GetFace(faceId);
        if (face.Loops.IsEmpty || ReadJoinPlane(face) is not { } plane)
            return false;

        // The side partitions have already placed the two rail vertices on the cap boundary.
        // Replace the cap's former corner run between those vertices by the exterior section.
        var loopId = face.Loops[0];
        var loop = GetLoop(loopId);
        var range = new ParameterInterval(section.DomainStart, section.DomainEnd);
        var start = section.Evaluate(range.Min);
        var end = section.Evaluate(range.Max, SplineKnotSide.Left);
        int first = -1, second = -1, oldCorner = -1;
        BrepVertexId a = default, b = default;
        var uses = loop.Edges;
        var count = uses.Length;
        if (count != loop.TrimCount)
            return false;
        for (var i = 0; i < uses.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var use = uses[i];
            var edge = GetEdge(use.Edge);
            if ((use.IsReversed ? edge.EndVertex : edge.StartVertex) is not { } vertex)
                return false;
            var point = GetVertex(vertex).Point;
            if (point.OffsetFrom(start).Length <= tolerance)
            {
                if (first >= 0)
                    return false;
                (first, a) = (i, vertex);
            }
            if (point.OffsetFrom(end).Length <= tolerance)
            {
                if (second >= 0)
                    return false;
                (second, b) = (i, vertex);
            }
            if (vertex == corner)
            {
                if (oldCorner >= 0)
                    return false;
                oldCorner = i;
            }
        }
        if (oldCorner < 0 || oldCorner == first || oldCorner == second)
            return false;

        BrepTrim? arc = null;
        if (continuation is { } shared)
        {
            var edge = GetEdge(shared);
            var remote = edge.StartVertex == corner ? edge.EndVertex : edge.EndVertex == corner ? edge.StartVertex : null;
            if ((first < 0) == (second < 0) || remote is not { } vertex ||
                GetVertex(vertex).Point.OffsetFrom(first < 0 ? start : end).Length > tolerance)
                return false;
            if (first < 0)
                (first, a) = (oldCorner, vertex);
            else
                (second, b) = (oldCorner, vertex);
            arc = new(shared, null, edge.StartVertex != corner, ProjectControlBoundary(edge, plane, face.Surface.ActiveSurfaceBounds, shared));
        }
        if (first < 0 || second < 0 || a == b)
            return false;
        var forward = Distance(first, oldCorner) < Distance(first, second);
        if (arc.HasValue)
        {
            // The retained rim runs through the old corner. The trim that meets
            // the other rail is the only cap edge removed at this end.
            forward = Distance(first, second) == 1;
            if (!forward && Distance(second, first) != 1)
                return false;
        }
        var from = forward ? first : second;
        var to = forward ? second : first;
        var leaving = new BrepEdgeId[Distance(from, to)];
        for (var i = 0; i < leaving.Length; i++)
        {
            var edge = uses[(from + i) % uses.Length].Edge;
            if (GetRadialEdgeUses(edge).Length != 2)
                return false;
            leaving[i] = edge;
        }

        var rib = new BrepEdgeId(_edges.Length);
        var trims = new List<BrepTrim> { new(rib, null, !forward, onCap) };
        if (arc is { } towardCorner && to == oldCorner)
            trims.Add(towardCorner with { IsReversed = !towardCorner.IsReversed });
        for (var i = 0; i < Distance(to, from); i++)
            trims.Add(loop.GetTrim((to + i) % uses.Length));
        if (arc is { } fromCorner && from == oldCorner)
            trims.Add(fromCorner);
        var bounds = face.Surface.ActiveSurfaceBounds;
        foreach (var point in onCap.ControlPoints)
            bounds = bounds.Include(new Point2d(point.X, point.Y));
        if (arc?.ParameterCurve is BSplineCurve arcTrim)
            foreach (var point in arcTrim.ControlPoints)
                bounds = bounds.Include(new Point2d(point.X, point.Y));
        var loops = _loops.ToArray();
        var faces = _faces.ToArray();
        loops[loopId.Index] = new(trims.ToArray());
        faces[faceId.Index] = new BrepFace(plane, bounds, face.Loops.ToArray(), face.FirstSideIsReversed, face.MassAttribute)
            .WithTolerance(face.Tolerance);
        body = new(_vertices, [.. _edges, new(section, range, a, b) { Tolerance = tolerance }], loops, faces, _shells, _regions,
            tolerance: Tolerance);
        installed = rib;
        detached = leaving;
        return true;

        int Distance(int from, int to) => to >= from ? to - from : count - from + to;
    }
}
