// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the under-feature sweep and reinsertion in blend/fillet_executive/session/keep_features.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal Brep? RoundBoxWithKeptConicalBoss(BrepEdgeRound selection, double tolerance, CancellationToken token,
        out BrepFaceId added)
    {
        added = default;
        if (_faces.Length != 8 || _edges.Length > 256 || _vertices.Length > 256 || _shells.Length != 2 ||
            _shells.Any(s => !s.WireEdges.IsEmpty || s.Vertex.HasValue || s.Faces.Length != s.AuthoredFaces.Length) ||
            _faces.Any(f => f.MassAttribute is not null || f.DraftedSurface is not null || f.NativeScrewProvenance is not null ||
                f.ProceduralBlend is not null || f.ProceduralSweep is not null) ||
            _edges.Any(e => e.MassAttribute is not null) || _vertices.Any(v => v.MassAttribute is not null) ||
            !IsManifoldSolid || GetMaterialCensus() != (1, 0) || GetRadialEdgeUses(selection.Edge) is not [var a, var b])
            return null;
        if (GetFace(a.Face).Loops.Length != 2) (a, b) = (b, a);
        if (a.LoopIndex != 0 || b.LoopIndex != 0 || GetFace(a.Face).Loops is not [_, var footprint] ||
            GetFace(b.Face).Loops.Length != 1 || _faces.Count(f => f.Loops.Length > 1) != 1)
            return null;
        try
        {
            if (_edges.Length == 15 && _faces.Any(f => f.SurfaceLabel is ConeFaceLabel { HalfAngleRadians: > 0 }))
                return RoundBoxOverConicalPit(selection, a.Face, footprint, tolerance, token, out added);
            var (origin, resolution) = ReadPlanarCellFrame(selection.Radius, tolerance);
            if (ReadFootprintStock(origin, resolution, tolerance, trackOrigins: true, token) is not { } separated ||
                separated.Stock is not { Faces.Length: 6, Edges.Length: 12, Vertices.Length: 8 } bare ||
                separated.Branches is not [var branch] || branch.Body.Faces.Length != 3 ||
                separated.Origins?.Edges is not { } edges || edges.Any(ids => ids.Length != 1))
                return null;
            var selected = Array.FindIndex(edges, ids => ids[0] == selection.Edge.Index);
            if (selected < 0 || !ExactRoundBuilder.TryRoundSelectedBoxEdges(bare,
                    [new(new(selected), selection.Radius)], out var rounded, out _, tolerance, token) || rounded.Faces.Length != 7)
                return null;
            var index = Array.FindIndex(rounded._faces, f => f.SurfaceLabel is CylinderFaceLabel);
            if (index < 0 || rounded._faces.Count(f => f.SurfaceLabel is CylinderFaceLabel) != 1 ||
                !CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid || !CheckOutwardSolid(cancellationToken: token).IsOutward)
                return null;
            var wallIndex = Array.FindIndex(_faces, f => f.SurfaceLabel is ConeFaceLabel);
            if (wallIndex < 0 || _faces[wallIndex] is not { SurfaceLabel: ConeFaceLabel cone, Loops.Length: 1 } wall ||
                !(cone.HalfAngleRadians < 0 && cone.Frame.ZAxis.Dot(branch.Attachment.Normal) > 1 - 1e-12) ||
                !wall.NurbsForm.LiesOnAnalyticSupport(new ConeSurface3d(cone.Frame, cone.RadiusAtOrigin, cone.HalfAngleRadians)) ||
                HasTiltedWall(wall, branch.Attachment.Normal))
                return null;
            var domain = wall.Surface.ActiveSurfaceBounds;
            var foot = cone.Frame.Translate(cone.Frame.ZAxis.Scale(domain.V.Min));
            var radius = cone.RadiusAtOrigin + domain.V.Min * Math.Tan(cone.HalfAngleRadians);
            var margin = Math.Max(tolerance, Tolerance);
            foreach (var e in _edges) margin = Math.Max(margin, e.Tolerance);
            foreach (var v in _vertices) margin = Math.Max(margin, v.Tolerance);
            foreach (var f in _faces) margin = Math.Max(margin, f.Tolerance);
            var heightAboveSupport = foot.Origin.OffsetFrom(origin).Dot(branch.Attachment.Normal) - branch.Attachment.Level;
            if (!(radius > 64 * margin) || Math.Abs(heightAboveSupport) > tolerance)
                return null;
            BrepFaceId? cap = null;
            var rim = GetLoop(footprint).Edges.ToArray().Select(use => use.Edge).ToHashSet();
            foreach (var edgeId in GetFaceEdgeIds(new(wallIndex)))
            {
                if (GetRadialEdgeUses(edgeId) is not [var c, var d]) return null;
                var neighbor = c.Face.Index == wallIndex ? d.Face : c.Face;
                if (neighbor == a.Face)
                {
                    if (!rim.Remove(edgeId)) return null;
                }
                else if (neighbor.Index != wallIndex)
                {
                    if (cap.HasValue && cap != neighbor) return null;
                    cap = neighbor;
                }
            }
            if (rim.Count != 0 || cap is not { } crown || ReadJoinPlane(GetFace(crown)) is null ||
                GetRoundFootprintSections(rounded._faces[index], foot, radius, tolerance,
                    Math.Min(Tolerance / 20, selection.Radius * 1e-7), token) is not { } sections)
                return null;
            var keep = new bool[_faces.Length];
            keep[wallIndex] = keep[crown.Index] = true;
            var branchShell = BrepStitcher.KeepFaces(this, keep);
            var pair = BrepStitcher.Compose([rounded, branchShell]);
            var wallId = new BrepFaceId(rounded._faces.Length + (wallIndex < crown.Index ? 0 : 1));
            var exterior = new List<BrepFaceUse>();
            for (var i = 0; i < rounded._faces.Length; i++) exterior.Add(rounded.ReadOutwardFaceUse(new(i)));
            for (var i = 0; i < keep.Length; i++)
                if (keep[i]) exterior.Add(new(new(exterior.Count), ReadOutwardFaceUse(new(i)).IsReversed));
            var band = new BrepFaceId(index);
            var body = pair.AttachConicalBossSkirts(wallId, band, foot, radius, sections, exterior, margin, token);
            if (body is null) return null;
            added = band;
            return body;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return null;
        }
    }
}
