// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the disjoint feature footprint in session/keep_features.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private bool IsCircularFeatureClearOfBand(BrepEdgeUseReference a, BrepEdgeUseReference b,
        BrepEdgeUseBinormal left, BrepEdgeUseBinormal right, Point3d origin, double radius, double tolerance,
        CancellationToken token)
    {
        if (a.LoopIndex != 0 || b.LoopIndex != 0 || _shells.Length != 2 ||
            _shells.Any(s => !s.WireEdges.IsEmpty || s.Vertex.HasValue) ||
            _faces.Any(f => f.DraftedSurface is not null || f.NativeScrewProvenance is not null ||
                f.ProceduralBlend is not null || f.ProceduralSweep is not null)) return false;
        var top = GetFace(a.Face).Loops.Length == 2 ? a.Face : b.Face;
        var across = a.Face == top ? left : right;
        if (GetFace(top).Loops is not [_, var footprint] || _faces.Count(f => f.Loops.Length == 2) != 1) return false;
        var wallIndex = Array.FindIndex(_faces, f => f.SurfaceLabel is CylinderFaceLabel);
        if (wallIndex < 0 || _faces[wallIndex] is not { SurfaceLabel: CylinderFaceLabel cylinder, Loops.Length: 1 } wall ||
            Math.Abs(cylinder.Frame.ZAxis.Dot(across.FaceNormal)) < 1 - 1e-12 ||
            !wall.NurbsForm.LiesOnAnalyticSupport(new CylinderSurface3d(cylinder.Frame, cylinder.Radius))) return false;
        var wallId = new BrepFaceId(wallIndex);
        var ring = GetLoop(footprint);
        if (ring.Edges.IsEmpty) return false;
        var margin = Math.Max(Tolerance, tolerance);
        foreach (var edge in _edges) margin = Math.Max(margin, edge.Tolerance);
        foreach (var vertex in _vertices) margin = Math.Max(margin, vertex.Tolerance);
        foreach (var face in _faces) margin = Math.Max(margin, face.Tolerance);
        foreach (var use in ring.Edges)
        {
            if (GetRadialEdgeUses(use.Edge) is not [var first, var second] ||
                !((first.Face == top && second.Face == wallId) || (first.Face == wallId && second.Face == top)) ||
                GetEdge(use.Edge).Curve is not BSplineCurve curve || !ClearsBand(curve.ControlPoints)) return false;
        }
        BrepFaceId? end = null;
        foreach (var edge in GetFaceEdgeIds(wallId))
        {
            if (GetRadialEdgeUses(edge) is not [var first, var second]) return false;
            var adjacent = first.Face == wallId ? second.Face : first.Face;
            if (adjacent == top || adjacent == wallId) continue;
            if (end is { } prior && prior != adjacent) return false;
            end = adjacent;
        }
        if (end is not { } cap || ReadJoinPlane(GetFace(cap)) is not { } plane ||
            !plane.AxisU.Cross(plane.AxisV).TryNormalizeDirection(out var capNormal) ||
            Math.Abs(capNormal.Dot(across.FaceNormal)) < 1 - 1e-12 ||
            !ClearsBand(wall.NurbsForm.ControlPoints) || !ClearsBand(GetFace(cap).NurbsForm.ControlPoints)) return false;
        for (var i = 0; i < _faces.Length; ++i)
        {
            token.ThrowIfCancellationRequested();
            if (i == wallIndex || i == cap.Index) continue;
            var f = _faces[i];
            if (f.Loops.Length != (i == top.Index ? 2 : 1) || ReadJoinPlane(f) is null ||
                GetLoop(f.Loops[0]).Edges is not { Length: 4 } outer) return false;
            foreach (var use in outer)
                if (!IsAffineBooleanEdge(GetEdge(use.Edge).Curve)) return false;
        }
        return true;

        // Positive rational weights keep the footprint and both complete feature surfaces
        // in the convex hulls of these controls, including the seam and the far cap.
        bool ClearsBand(ReadOnlySpan<Point3d> controls)
        {
            foreach (var point in controls)
            {
                var delta = new RoundedVector3d(point) - new RoundedVector3d(origin);
                if (!((delta.Dot(new(across.Binormal)) - radius).Low > margin)) return false;
            }
            return true;
        }
    }

    private Brep? AbsorbPiecewiseRoundoff(CancellationToken token)
    {
        var limit = CertifiedGeometry.Gamma(256) * _vertices.Max(v => v.Point.MaximumMagnitude);
        var adjusted = UpdateTolerances(token).Body;
        for (var i = 0; i < _edges.Length; ++i)
            if (adjusted._edges[i].Tolerance > Math.Max(limit, _edges[i].Tolerance)) return null;
        for (var i = 0; i < _vertices.Length; ++i)
            if (adjusted._vertices[i].Tolerance > Math.Max(limit, _vertices[i].Tolerance)) return null;
        return adjusted;
    }
}
