// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts max_ball_over_side_edge and end_refusal_past_side_edge in blend/blend_corner/end.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal static bool TryReadOpenShaftFlatEndFit(Brep source, BrepEdgeRound selection, double tolerance,
        CancellationToken token, [NotNullWhen(true)] out Brep? retry, out Point3d midpoint, out double fitRadius)
    {
        retry = null;
        midpoint = default;
        fitRadius = 0;
        token.ThrowIfCancellationRequested();
        if ((source.Faces.Length, source.Edges.Length, source.Vertices.Length, source.Loops.Length) != (4, 6, 4, 4) ||
            (uint)selection.Edge.Index >= (uint)source.Edges.Length || !(selection.Radius > 0 && double.IsFinite(selection.Radius)) ||
            !(tolerance > 0 && double.IsFinite(tolerance)) ||
            source.GetEdge(selection.Edge) is not { Curve: BSplineCurve { Degree: 2 }, MassAttribute: null } selected ||
            !(selected.Tolerance > 0) || source.GetRadialEdgeUses(selection.Edge) is not [var a, var b] || a.Face == b.Face)
            return false;

        var (wall, flat) = source.GetFace(a.Face).SurfaceLabel is CylinderFaceLabel ? (a.Face, b.Face) : (b.Face, a.Face);
        var cylinder = source.GetFace(wall);
        var plane = source.GetFace(flat);
        if (cylinder is not { SurfaceLabel: CylinderFaceLabel label, Loops: [var cylinderLoop] } ||
            plane.Loops is not [var flatLoop] || !AffineSurfaceChart.TryCreate(plane.Surface, out var cut))
            return false;
        var guideIds = source.GetLoop(cylinderLoop).Edges.ToArray().Select(use => use.Edge)
            .Intersect(source.GetLoop(flatLoop).Edges.ToArray().Select(use => use.Edge)).ToArray();
        if (guideIds.Length is < 1 or > 2 || !guideIds.Contains(selection.Edge) ||
            !TryReadFlatShaftEnds(source, wall, flat, guideIds, out _, out _, out var first, out var last) ||
            first.Id != last.Id || !AffineSurfaceChart.TryCreate(source.GetFace(first.Id).Surface, out var floor))
            return false;

        var axis = label.Frame.ZAxis;
        var normal = cut.Frame.ZAxis;
        if (normal.Dot(axis) > 0)
            normal = normal.Scale(-1);
        var slope = -normal.Dot(axis);
        if (!normal.Add(axis.Scale(slope)).TryGetLengthAndDirection(out var cosine, out var forward) ||
            !(slope > 0 && slope < .25 && cosine > .95))
            return false;
        var origin = label.Frame.Origin;
        var root = origin.Along(axis, floor.Frame.Origin.OffsetFrom(origin).Dot(axis));
        var depth = cut.Frame.Origin.OffsetFrom(root).Dot(normal) / cosine;
        if (!(depth > 0 && depth < label.Radius))
            return false;

        // On the bottom circle the center of a radius-r ball on the inward cylinder
        // spans x >= -(R-r). Contact with the flat at floor height needs x = depth-r/cos.
        // At the last possible contact both equal the rear radial extremum.
        var peak = (depth + label.Radius) * cosine / (1 + cosine);
        var reach = Math.Min(tolerance / 16, CertifiedGeometry.Gamma(1024) * Math.Max(1,
            Math.Max(label.Radius, Math.Max(root.MaximumMagnitude, cut.Frame.Origin.MaximumMagnitude))));
        if (!(reach > 0 && double.IsFinite(reach)) || !(((RoundedInterval)selection.Radius - peak).Low > tolerance))
            return false;
        var fit = peak - 1000 * selected.Tolerance;
        if (!(fit > tolerance && ((RoundedInterval)peak - fit).Low > tolerance) ||
            !TryPrepareOpenShaftFlatEndGeometry(source, selection.Edge, fit, tolerance, out var geometry, token) ||
            geometry.Cylinder != wall || geometry.Wall != flat || geometry.Bottom != first.Id ||
            !HasPeakOnRetainedRims(source, geometry, root.Along(forward, -label.Radius), reach))
            return false;
        var at = selected.Curve.Evaluate(selected.Interval.Midpoint);
        if (!at.IsFinite || !TryCloseFlatShaftRound(source, geometry, tolerance, token, out retry))
            return false;
        midpoint = at;
        fitRadius = fit;
        return true;
    }

    private static bool HasPeakOnRetainedRims(Brep source, OpenShaftFlatEndGeometry geometry, Point3d rear, double reach)
    {
        var first = source.GetEdge(geometry.First.Rim);
        var last = source.GetEdge(geometry.Last.Rim);
        if (!TryLocate(first, out var firstHit))
            return false;
        if (geometry.First.Rim == geometry.Last.Rim)
            return first.Interval.Min < firstHit && firstHit < first.Interval.Max;
        if (!TryLocate(last, out var lastHit))
            return false;
        var join = EndAt(first, firstHit);
        return join.HasValue && EndAt(last, lastHit) == join && join != geometry.First.OriginalCorner &&
               join != geometry.Last.OriginalCorner &&
               CurveGapQueries.TryBoundPointDistance(source.GetVertex(join.Value).Point, rear, out var distance) && distance <= reach;

        bool TryLocate(BrepEdge edge, out double station)
        {
            station = 0;
            if (edge.Curve.SolvePoint(rear, new(CurvePointQuery.Intersect, reach), edge.Interval) is not [var hit] ||
                hit.IsRange || !CurveGapQueries.TryBoundPointDistance(hit.Point, rear, out var distance) || !(distance <= reach))
                return false;
            station = hit.Parameters.Min;
            return true;
        }

        static BrepVertexId? EndAt(BrepEdge edge, double station) =>
            station == edge.Interval.Min ? edge.StartVertex : station == edge.Interval.Max ? edge.EndVertex : null;
    }
}
