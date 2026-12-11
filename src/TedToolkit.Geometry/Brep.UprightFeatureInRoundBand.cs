// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the circular feature retained through a convex band in session/keep_features.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal Brep? RoundThroughUprightCircularFeature(BrepEdgeRound round, CancellationToken token, out BrepFaceId band)
    {
        const double tolerance = 1e-8;
        band = default;
        if (_faces.Length != 8 || _edges.Length > 32 || _vertices.Length > 32 || _shells.Length != 2 ||
            !IsManifoldSolid || GetMaterialCensus() != (1, 0) ||
            _shells.Any(s => s.Vertex.HasValue || !s.WireEdges.IsEmpty || s.Faces.Length != s.AuthoredFaces.Length) ||
            _faces.Any(f => f.MassAttribute is not null || f.DraftedSurface is not null || f.NativeScrewProvenance is not null ||
                f.ProceduralBlend is not null || f.ProceduralSweep is not null) ||
            _edges.Any(e => e.MassAttribute is not null) || _vertices.Any(v => v.MassAttribute is not null) ||
            GetRadialEdgeUses(round.Edge) is not [var a, var b] || a.LoopIndex != 0 || b.LoopIndex != 0)
            return null;
        if (GetFace(a.Face).Loops.Length != 2) (a, b) = (b, a);
        var roof = GetFace(a.Face);
        if (roof.Loops is not [var outline, var rim] || ReadJoinPlane(roof) is null || ReadJoinPlane(GetFace(b.Face)) is null)
            return null;
        try
        {
            var wallId = Array.FindIndex(_faces, f => f.SurfaceLabel is CylinderFaceLabel);
            if (wallId < 0 || _faces[wallId] is not { SurfaceLabel: CylinderFaceLabel cylinder, Loops.Length: 1 } wall ||
                !wall.NurbsForm.LiesOnAnalyticSupport(new CylinderSurface3d(cylinder.Frame, cylinder.Radius))) return null;
            var guide = GetEdge(round.Edge);
            if (!TryReadChamferFaceSides(a.Face, b.Face, out var outside, out _) ||
                !TryGetEdgeUseBinormal(a, guide.Interval.Midpoint, outside, out var upper, projectWhenTrimMissing: true) ||
                upper.FaceNormal.Dot(cylinder.Frame.ZAxis) < 1 - 1e-12) return null;
            var roofPoint = guide.Curve.Evaluate(guide.Interval.Midpoint);
            var foot = cylinder.Frame.Translate(cylinder.Frame.ZAxis.Scale(roofPoint.OffsetFrom(cylinder.Frame.Origin).Dot(cylinder.Frame.ZAxis)));
            var margin = Math.Max(Tolerance, _edges.Max(e => e.Tolerance));
            margin = Math.Max(margin, Math.Max(_vertices.Max(v => v.Tolerance), _faces.Max(f => f.Tolerance)));
            var radius = cylinder.Radius;
            var bound = Math.Min(Tolerance / 20, round.Radius * 1e-7);
            if (!(radius > 128 * margin && bound > tolerance && CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid &&
                CheckOutwardSolid(cancellationToken: token).IsOutward)) return null;
            var originalRim = GetLoop(rim).Edges.ToArray().Select(e => e.Edge).ToHashSet();
            BrepFaceId? capId = null;
            foreach (var edge in GetFaceEdgeIds(new(wallId)))
            {
                if (GetRadialEdgeUses(edge) is not [var c, var d]) return null;
                var adjacent = c.Face.Index == wallId ? d.Face : c.Face;
                if (adjacent == a.Face)
                {
                    if (!originalRim.Remove(edge)) return null;
                }
                else if (adjacent.Index != wallId)
                {
                    if (capId is { } known && known != adjacent) return null;
                    capId = adjacent;
                }
            }
            if (originalRim.Count != 0 || capId is not { } cap || ReadJoinPlane(GetFace(cap)) is not { } end ||
                GetFace(cap).Loops is not [var capLoop] || GetLoop(capLoop).Edges is not [var capUse] ||
                GetEdge(capUse.Edge) is not { StartVertex: { } first, EndVertex: { } last } || first != last ||
                !end.AxisU.Cross(end.AxisV).TryNormalizeDirection(out var normal) || Math.Abs(normal.Dot(foot.ZAxis)) < 1 - 1e-12)
                return null;
            var height = end.Origin.OffsetFrom(foot.Origin).Dot(foot.ZAxis);
            var stockFaces = (BrepFace[])_faces.Clone();
            stockFaces[a.Face.Index] = roof.WithLoops([outline]);
            var kept = Enumerable.Range(0, _faces.Length).Where(i => i != wallId && i != cap.Index)
                .Select(i => ReadOutwardFaceUse(new(i))).ToArray();
            var origins = new SupportOffsetLineage();
            var bare = CreateFootprintSolid(stockFaces, _loops, kept, Tolerance, origins);
            if (origins.Edges is not { } sources) return null;
            var selected = Array.FindIndex(sources, ids => ids.Length == 1 && ids[0] == round.Edge.Index);
            if (selected < 0 || !ExactRoundBuilder.TryRoundSelectedBoxEdges(bare, [new(new(selected), round.Radius)],
                out var skin, out _, tolerance, token)) return null;
            var idx = Array.FindIndex(skin._faces, f => f.SurfaceLabel is CylinderFaceLabel);
            if (idx < 0 || skin._faces.Length != 7 ||
                GetRoundFootprintSections(skin._faces[idx], foot, radius, tolerance, bound, token) is not { } sections)
                return null;
            var lowest = sections.Min(s => s.WallUv.ControlPoints.ToArray().Min(p => p.Y));
            if (!(height > 64 * margin || height < lowest - 64 * margin)) return null;
            var originalVolume = GetVolume(tolerance);
            var featureVolume = Math.PI * radius * radius * height;
            if (Math.Abs(originalVolume - bare.GetVolume(tolerance) - featureVolume) > 1e-9 * originalVolume) return null;
            var result = skin.AttachUprightRoundWall(new(idx), foot, radius, round.Radius, height, sections, bound, token);
            if (result is null) return null;
            // The band's cut depth is monotone across the feature. Its extrema bound the
            // volume of the continued column between the old platform and the round.
            var shallow = sections.Max(s => s.WallUv.ControlPoints.ToArray().Max(p => p.Y));
            var column = result.GetVolume(tolerance) - skin.GetVolume(tolerance) - featureVolume;
            var area = Math.PI * radius * radius;
            if (!(column > area * (-shallow - 2 * bound) && column < area * (-lowest + 2 * bound))) return null;
            band = new(idx);
            return result;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return null;
        }
    }
}
