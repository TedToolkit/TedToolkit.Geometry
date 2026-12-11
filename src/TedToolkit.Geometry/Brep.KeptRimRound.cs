// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the cleared boss on a complete circular rim in session/keep_features.rs (#16636).

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal Brep? RoundRimWithKeptBoss(BrepEdgeRound round, CancellationToken token, out BrepFaceId added,
        out (BrepFaceId Support, BrepFaceId Wall)? material)
    {
        const double tolerance = 1e-8;
        added = default;
        material = null;
        if (_faces.Length != 5 || _edges.Length > 256 || _shells.Length != 2 || GetMaterialCensus() != (1, 0) || !IsManifoldSolid ||
            _shells.Any(s => !s.WireEdges.IsEmpty || s.Vertex.HasValue || s.AuthoredFaces.Length != s.Faces.Length) ||
            _edges.Any(e => e.MassAttribute is not null) || _vertices.Any(v => v.MassAttribute is not null) ||
            _faces.Any(f => f.MassAttribute is not null || f.DraftedSurface is not null || f.NativeScrewProvenance is not null ||
                f.ProceduralBlend is not null || f.ProceduralSweep is not null) ||
            GetRadialEdgeUses(round.Edge) is not [var a, var b])
            return null;
        if (GetFace(a.Face).Loops.Length != 2) (a, b) = (b, a);
        if (a.LoopIndex != 0 || GetFace(a.Face).Loops.Length != 2 ||
            GetFace(b.Face).SurfaceLabel is not CylinderFaceLabel cylinder ||
            !(cylinder.Radius - round.Radius > tolerance))
            return null;

        try
        {
            var (origin, resolution) = ReadPlanarCellFrame(round.Radius, tolerance);
            if (ReadFootprintStock(origin, resolution, tolerance, trackOrigins: true, token) is not { } footprint ||
                footprint.Branches is not [var branch] || branch.Body.Faces.Length != 3 ||
                footprint.Stock is not { Faces.Length: 3, Edges.Length: 3, Vertices.Length: 2, Loops.Length: 3 } bare ||
                footprint.Origins is not { Faces: { } faceOrigins, Edges: { } edgeOrigins } ||
                faceOrigins.Any(ids => ids.Length != 1) || edgeOrigins.Any(ids => ids.Length != 1))
                return null;
            var bareEdge = Array.FindIndex(edgeOrigins, ids => ids[0] == round.Edge.Index);
            if (bareEdge < 0 || !ExactRoundBuilder.TryRoundPrimitiveCylinderRim(bare, new(bareEdge), round.Radius,
                    tolerance, out var skin, out var torus) || skin.GetFace(torus).SurfaceLabel is not TorusFaceLabel band)
                return null;

            var baseFaces = faceOrigins.Select(ids => ids[0]).ToHashSet();
            var limit = band.MajorRadius;
            var clearance = Math.Max(tolerance, Tolerance);
            foreach (var edge in _edges) clearance = Math.Max(clearance, edge.Tolerance);
            foreach (var vertex in _vertices) clearance = Math.Max(clearance, vertex.Tolerance);
            foreach (var face in _faces) clearance = Math.Max(clearance, face.Tolerance);
            for (var i = 0; i < _faces.Length; ++i)
            {
                if (baseFaces.Contains(i)) continue;
                if (ConeClearsRimRail(_faces[i], cylinder.Frame, limit, clearance)) continue;
                // The radial norm on the plane perpendicular to the stock axis is convex. If all controls
                // are inside the retained disk the complete trimmed face clears the round, even over an overhang.
                foreach (var point in _faces[i].Surface.ControlPoints)
                {
                    var delta = new RoundedVector3d(point) - new RoundedVector3d(cylinder.Frame.Origin);
                    var radial = delta.Cross(new(cylinder.Frame.ZAxis)).ScaledLength().High;
                    if (!(radial + clearance < limit))
                    {
                        if (ReadRimMaterialWall(a.Face, round.Edge, cylinder, limit, branch.Attachment.Normal, clearance, token) is { } wall)
                            material = (a.Face, wall);
                        return null;
                    }
                }
            }
            if (!CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
                !CheckOutwardSolid(cancellationToken: token).IsOutward)
                return null;

            var result = AttachRoundedCylinderSkin(bare, skin, faceOrigins, edgeOrigins, torus, out var made);
            if (result is null || result.GetMaterialCensus() != (1, 0) || !result.IsManifoldSolid ||
                !result.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
                !result.CheckOutwardSolid(cancellationToken: token).IsOutward)
                return null;
            added = made;
            return result;
        }
        catch (Exception error) when (error is ArgumentException or InvalidOperationException or ArithmeticException or NotSupportedException)
        {
            return null;
        }
    }

    private static bool ConeClearsRimRail(BrepFace face, Frame3d stock, double rail, double clearance)
    {
        if (face.SurfaceLabel is not ConeFaceLabel cone) return false;
        var support = new ConeSurface3d(cone.Frame, cone.RadiusAtOrigin, cone.HalfAngleRadians);
        if (!face.Surface.LiesOnAnalyticSupport(support)) return false;
        var coneOrigin = new RoundedVector3d(cone.Frame.Origin);
        var stockAxis = new RoundedVector3d(stock.ZAxis);
        var coneAxis = new RoundedVector3d(cone.Frame.ZAxis);
        var centerOffset = (coneOrigin - new RoundedVector3d(stock.Origin)).Cross(stockAxis).ScaledLength();
        var transverse = coneAxis.Cross(stockAxis).ScaledLength();
        var min = double.PositiveInfinity;
        var max = double.NegativeInfinity;
        foreach (var p in face.Surface.ControlPoints)
        {
            var h = (new RoundedVector3d(p) - coneOrigin).Dot(coneAxis);
            min = Math.Min(min, h.Low);
            max = Math.Max(max, h.High);
        }
        // Positive rational weights bound the entire wall height. At each such height the
        // conical cross-section is a disk of radius |r0 + z*tan(a)| about the feature axis.
        var heights = new RoundedInterval(min, max);
        var radii = cone.RadiusAtOrigin + heights * support.Slope;
        return (centerOffset + transverse * heights.Magnitude + radii.Magnitude + clearance).High < rail;
    }

    private BrepFaceId? ReadRimMaterialWall(BrepFaceId support, BrepEdgeId guide, CylinderFaceLabel stock,
        double contactRadius, Vector3d up, double clearance, CancellationToken token)
    {
        var wall = Array.FindIndex(_faces, f => f.SurfaceLabel is ConeFaceLabel);
        if (wall < 0 || _faces[wall] is not { SurfaceLabel: ConeFaceLabel cone, Loops.Length: 1 } face ||
            cone.HalfAngleRadians >= 0 || cone.Frame.ZAxis.Dot(up) < 1 - 1e-12 ||
            !face.NurbsForm.LiesOnAnalyticSupport(new ConeSurface3d(cone.Frame, cone.RadiusAtOrigin, cone.HalfAngleRadians)) ||
            GetFace(support).Loops is not [_, var hole] || GetLoop(hole).Edges.IsEmpty)
            return null;
        foreach (var rim in GetLoop(hole).Edges)
        {
            if (GetRadialEdgeUses(rim.Edge) is not [var a, var b] ||
                !((a.Face == support && b.Face.Index == wall) || (b.Face == support && a.Face.Index == wall))) return null;
        }
        // On the platform the rail is a complete circle of the torus's major radius.
        // Its nearest and farthest points with respect to the conical boss decide whether
        // it traverses the footprint. Strict clearance keeps a tangency out of this diagnostic.
        var e = GetEdge(guide);
        var rimPoint = e.Curve.Evaluate(e.Interval.Midpoint);
        var axis = stock.Frame.ZAxis;
        var center = stock.Frame.Origin.Along(axis, rimPoint.OffsetFrom(stock.Frame.Origin).Dot(axis));
        var level = center.OffsetFrom(cone.Frame.Origin).Dot(up);
        var foot = cone.Frame.Origin.Along(up, level);
        var domain = face.Surface.ActiveSurfaceBounds.V;
        var radius = cone.RadiusAtOrigin + level * Math.Tan(cone.HalfAngleRadians);
        var step = 8 * Math.Max(clearance, 1e-8);
        if (Math.Abs(level - domain.Min) > clearance || domain.Max - level <= 2 * step ||
            !foot.OffsetFrom(center).TryGetLengthAndDirection(out var spacing, out var toward) ||
            !(spacing + radius < stock.Radius - clearance && spacing + contactRadius > radius + clearance &&
              Math.Abs(spacing - contactRadius) + clearance + step * Math.Abs(Math.Tan(cone.HalfAngleRadians)) < radius))
            return null;
        var inFoot = center.Along(toward, contactRadius);
        var clear = center.Along(toward, -contactRadius);
        token.ThrowIfCancellationRequested();
        if (!CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid || !CheckOutwardSolid().IsOutward ||
            !RegionIs(inFoot.Along(up, step), false) || !RegionIs(inFoot.Along(up, -step), false) ||
            !RegionIs(clear.Along(up, step), true) || !RegionIs(clear.Along(up, -step), false)) return null;
        return new(wall);

        bool RegionIs(Point3d point, bool isVoid) =>
            ClassifyPoint(point, tolerance: clearance / 8, bodyTolerance: clearance / 8).Region is { } region &&
            GetRegion(region).IsVoid == isVoid;
    }

    private Brep? AttachRoundedCylinderSkin(Brep bare, Brep skin, int[][] faceOrigins, int[][] edgeOrigins,
        BrepFaceId band, out BrepFaceId made)
    {
        made = default;
        if (skin is not { Vertices.Length: 3, Edges.Length: 5, Loops.Length: 4, Faces.Length: 4 } || band.Index != 3)
            return null;
        // The certified primitive rim editor retains the compact stock's IDs and appends the new
        // rail, seam, vertex, loop, and band. Map its changes back to the original body's ID space.
        int[] faceIds = [..faceOrigins.Select(ids => ids[0]), _faces.Length];
        int[] edgeIds = [..edgeOrigins.Select(ids => ids[0]), _edges.Length, _edges.Length + 1];
        var loopIds = new int[4];
        var vertexIds = new[] { -1, -1, _vertices.Length };
        for (var i = 0; i < bare._faces.Length; ++i)
        {
            if (bare._faces[i].Loops is not [var outline] || !ReferenceEquals(bare._faces[i].NurbsForm, _faces[faceIds[i]].NurbsForm))
                return null;
            loopIds[outline.Index] = _faces[faceIds[i]].Loops[0].Index;
        }
        loopIds[3] = _loops.Length;
        for (var i = 0; i < bare._edges.Length; ++i)
        {
            var before = bare._edges[i];
            var original = _edges[edgeIds[i]];
            if (!ReferenceEquals(before.Curve, original.Curve) || !Map(before.StartVertex, original.StartVertex) ||
                !Map(before.EndVertex, original.EndVertex)) return null;
        }
        if (vertexIds.Contains(-1)) return null;
        BrepVertex[] vertices = [.._vertices, default];
        BrepEdge[] edges = [.._edges, default, default];
        BrepFace[] faces = [.._faces, null!];
        BrepLoop[] loops = [.._loops, null!];
        for (var i = 0; i < skin._vertices.Length; ++i) vertices[vertexIds[i]] = skin._vertices[i];
        for (var i = 0; i < skin._edges.Length; ++i)
        {
            var edge = skin._edges[i];
            if (edge.StartVertex is not { } from || edge.EndVertex is not { } to) return null;
            edges[edgeIds[i]] = edge with { StartVertex = new(vertexIds[from.Index]), EndVertex = new(vertexIds[to.Index]) };
        }
        for (var i = 0; i < skin._loops.Length; ++i)
        {
            var loop = skin._loops[i];
            var trims = new BrepTrim[loop.TrimCount];
            for (var j = 0; j < trims.Length; ++j)
            {
                var trim = loop.GetTrim(j);
                if (trim.Edge is not { } edge || trim.SingularVertex.HasValue) return null;
                trims[j] = trim with { Edge = new(edgeIds[edge.Index]) };
            }
            loops[loopIds[i]] = new(trims);
        }
        for (var i = 0; i < skin._faces.Length; ++i)
        {
            var face = skin._faces[i];
            if (face.Loops is not [var outer]) return null;
            var id = faceIds[i];
            var holes = i < bare._faces.Length ? _faces[id].Loops[1..] : [];
            if (!holes.IsEmpty && !ReferenceEquals(face.NurbsForm, _faces[id].NurbsForm)) return null;
            faces[id] = face.WithLoops([new(loopIds[outer.Index]), ..holes]);
        }
        var added = new BrepFaceId(faceIds[band.Index]);
        var shells = Array.ConvertAll(_shells, shell =>
        {
            var stockWall = Array.FindIndex(faceOrigins, ids => _faces[ids[0]].SurfaceLabel is CylinderFaceLabel);
            var wallSide = shell.Faces.ToArray().Single(use => use.Face.Index == faceIds[stockWall]);
            var matching = skin._shells.Single(candidate => candidate.Faces.ToArray()
                .Any(use => use.Face.Index == stockWall && use.IsReversed == wallSide.IsReversed));
            var bandSide = matching.Faces.ToArray().Single(use => use.Face == band);
            return new BrepShell(shell.Region, [..shell.Faces, new(added, bandSide.IsReversed)]);
        });
        made = added;
        return new(vertices, edges, loops, faces, shells, _regions, Tolerance);

        bool Map(BrepVertexId? from, BrepVertexId? to)
        {
            if (from is not { } f || to is not { } t || vertexIds[f.Index] >= 0 && vertexIds[f.Index] != t.Index) return false;
            vertexIds[f.Index] = t.Index;
            return true;
        }
    }
}
