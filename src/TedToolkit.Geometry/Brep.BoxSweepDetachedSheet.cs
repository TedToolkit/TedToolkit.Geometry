// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the detached line sheet and the final sweep union in sweep/topology_sweep/engine.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private Brep? ReadDetachedBoxSweepSheet(Brep primary, Brep lower, CancellationToken cancellationToken)
    {
        if (lower._faces is not [var face] || face.Loops is not [var loop] || lower._edges.Length != 4 ||
            lower._vertices.Length != 4 || lower._regions is not [{ IsExterior: true }] || lower._shells is not [var shell] ||
            shell.Faces.Length != 2 || !shell.WireEdges.IsEmpty || shell.Vertex.HasValue)
            return null;

        var zone = Math.Max(primary.Tolerance, lower.Tolerance);
        if (primary.GetBounds(modelTolerance: zone).TryIntersect(lower.GetBounds(modelTolerance: zone), out _))
            return null;

        var wires = new HashSet<BrepEdgeId>();
        foreach (var originalShell in _shells)
            if (GetRegion(originalShell.Region).IsExterior)
                foreach (var wire in originalShell.WireEdges)
                    if (GetRadialEdgeUses(wire).IsEmpty)
                        wires.Add(wire);
        if (wires.Count != 1)
            return null;
        var profile = GetEdge(wires.Single());
        if (profile.Curve is not (LineSegment3d or BSplineCurve { Degree: 1, ControlPoints: [_, _] }) ||
            profile.StartVertex is not { } a || profile.EndVertex is not { } b)
            return null;

        // The detached wall starts with the profile's opposite coedge. Its other side
        // starts on the mate of the same edge. The disjoint union appends this face.
        var reversed = profile.RayTraversalIsReversed;
        var from = GetVertex(reversed ? a : b).Point;
        var to = GetVertex(reversed ? b : a).Point;
        foreach (var trim in lower.GetLoop(loop).Edges)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edge = lower.GetEdge(trim.Edge);
            if (edge.StartVertex is not { } first || edge.EndVertex is not { } second)
                continue;
            var p = lower.GetVertex(first).Point;
            var q = lower.GetVertex(second).Point;
            if (p == from && q == to || p == to && q == from)
            {
                SweepLoopHeads heads = p == from ? new(first, second) : new(second, first);
                var detached = !reversed && profile.Interval == new ParameterInterval(0, 1)
                    ? lower.ReadDetachedRailCurves(trim.Edge, cancellationToken) ?? lower : lower;
                return detached.ApplyBoxSweepChartOrder([new(0)], [reversed], [heads], cancellationToken);
            }
        }
        return null;
    }

    private Brep? ReadDetachedRailCurves(BrepEdgeId profile, CancellationToken cancellationToken)
    {
        var edges = (BrepEdge[])_edges.Clone();
        for (var i = 0; i < edges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (i == profile.Index)
                continue;
            var edge = edges[i];
            if (edge.Curve is not BSplineCurve { Degree: 1, ControlPoints: [var a, var b] } ||
                edge.Interval != new ParameterInterval(0, 1))
                return null;
            // The input profile is the trimmed wire's stored spline. The far profile
            // and both rails come from the recognized plane's isoparametric curves.
            edges[i] = edge with { Curve = new LineSegment3d(a, b), CurveLabel = null };
        }
        return new(_vertices, edges, _loops, _faces, _shells, _regions, _authoredRadialUses, tolerance: Tolerance);
    }
}
