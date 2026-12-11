// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts per-chain support ownership in blend/fillet_executive/session/keep_features.rs (#22144).

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private sealed record CircularAttachment(BrepFaceId Support, BrepFaceId Wall, BrepFaceId End, Vector3d Outward, bool ProjectsOut);

    private CircularAttachment? ReadIndependentRoundAttachment(BrepFaceId support, double tolerance)
    {
        var cap = GetFace(support);
        if (cap.Loops is not [_, var opening] || ReadJoinPlane(cap) is not { } plane ||
            !plane.AxisU.Cross(plane.AxisV).TryNormalizeDirection(out var outward)) return null;
        if (ReadOutwardFaceUse(support).IsReversed) outward = outward.Scale(-1);
        BrepFaceId? wall = null;
        var loop = GetLoop(opening);
        if (loop.Edges.IsEmpty || loop.TrimCount != loop.Edges.Length) return null;
        foreach (var use in loop.Edges)
        {
            if (GetRadialEdgeUses(use.Edge) is not [var a, var b] || (a.Face == support) == (b.Face == support)) return null;
            var neighbor = a.Face == support ? b.Face : a.Face;
            if (wall.HasValue && neighbor != wall) return null;
            wall = neighbor;
        }
        if (wall is not { } side || GetFace(side) is not { Loops.Length: 1 } face) return null;
        ISurface3d? analytic = face.SurfaceLabel switch
        {
            CylinderFaceLabel tube when Math.Abs(tube.Frame.ZAxis.Dot(outward)) >= 1 - 1e-12 => new CylinderSurface3d(tube.Frame, tube.Radius),
            ConeFaceLabel cone when Math.Abs(cone.Frame.ZAxis.Dot(outward)) >= 1 - 1e-12 => new ConeSurface3d(cone.Frame, cone.RadiusAtOrigin, cone.HalfAngleRadians),
            _ => null,
        };
        if (analytic is null || !face.NurbsForm.LiesOnAnalyticSupport(analytic)) return null;
        BrepFaceId? end = null;
        foreach (var id in GetFaceEdgeIds(side))
        {
            if (GetRadialEdgeUses(id) is not [var a, var b] || (a.Face != side && b.Face != side)) return null;
            var neighbor = a.Face == side ? b.Face : a.Face;
            if (neighbor == side || neighbor == support) continue;
            if (end.HasValue && end != neighbor) return null;
            end = neighbor;
        }
        if (end is not { } far || GetFace(far) is not { Loops.Length: 1 } tip || ReadJoinPlane(tip) is not { } disk ||
            !disk.AxisU.Cross(disk.AxisV).TryNormalizeDirection(out var diskNormal) ||
            Math.Abs(diskNormal.Dot(outward)) < 1 - 1e-12) return null;
        var depth = disk.Origin.OffsetFrom(plane.Origin).Dot(outward);
        return Math.Abs(depth) > tolerance ? new(support, side, far, outward, depth > 0) : null;
    }

    private bool AreOpposingFootprintsClearOfRound(BrepEdgeUseReference first, BrepEdgeUseReference second,
        BrepEdgeUseBinormal left, BrepEdgeUseBinormal right, Point3d origin, double radius, double tolerance,
        CancellationToken token)
    {
        if (first.LoopIndex != 0 || second.LoopIndex != 0 || _shells.Length != 2 ||
            _shells.Any(s => s.Vertex.HasValue || !s.WireEdges.IsEmpty || s.AuthoredFaces.Length != s.Faces.Length) ||
            _faces.Any(f => f.DraftedSurface is not null || f.NativeScrewProvenance is not null ||
                f.ProceduralBlend is not null || f.ProceduralSweep is not null)) return false;
        var supports = Enumerable.Range(0, _faces.Length).Where(i => _faces[i].Loops.Length == 2).ToArray();
        if (supports.Length != 2) return false;
        var top = GetFace(first.Face).Loops.Length == 2 ? first.Face : second.Face;
        if (!supports.Contains(top.Index)) return false;
        var other = new BrepFaceId(supports[0] == top.Index ? supports[1] : supports[0]);
        var reach = Math.Max(tolerance, Tolerance);
        foreach (var e in _edges) reach = Math.Max(reach, e.Tolerance);
        foreach (var v in _vertices) reach = Math.Max(reach, v.Tolerance);
        foreach (var f in _faces) reach = Math.Max(reach, f.Tolerance);
        if (ReadIndependentRoundAttachment(top, reach) is not { ProjectsOut: true } boss ||
            ReadIndependentRoundAttachment(other, reach) is not { ProjectsOut: false } hole ||
            GetFace(hole.Wall).SurfaceLabel is not CylinderFaceLabel || boss.Outward.Dot(hole.Outward) > -1 + 1e-12) return false;
        var across = (top == first.Face ? left : right).Binormal;
        var attachments = new HashSet<BrepFaceId> { boss.Wall, boss.End, hole.Wall, hole.End };
        if (attachments.Count != 4) return false;
        for (int i = 0; i < _faces.Length; ++i)
        {
            token.ThrowIfCancellationRequested();
            var face = _faces[i];
            if (attachments.Contains(new(i)))
            {
                // Every point on each trimmed branch lies in its positive-weight support hull.
                foreach (var point in face.Surface.ControlPoints)
                {
                    var delta = new RoundedVector3d(point) - new RoundedVector3d(origin);
                    if (!((delta.Dot(new(across)) - radius).Low > reach)) return false;
                }
            }
            else if (ReadJoinPlane(face) is null || GetLoop(face.Loops[0]).Edges is not { Length: 4 } boundary ||
                boundary.ToArray().Any(use => !IsAffineBooleanEdge(GetEdge(use.Edge).Curve))) return false;
        }
        return true;
    }

    internal Brep? RoundIndependentFeatureChains(ReadOnlySpan<BrepEdgeRound> rounds, double tolerance,
        CancellationToken token, out BrepFaceId[] added)
    {
        added = [];
        if (rounds.Length is < 1 or > 2 || _faces.Length is not (10 or 11) || _edges.Length > 256 || _vertices.Length > 256 ||
            _faces.Count(f => f.Loops.Length == 2) != 2 || !IsManifoldSolid || GetMaterialCensus() != (1, 0)) return null;
        BrepEdgeRound? straight = null, ring = null;
        foreach (var round in rounds)
        {
            var edge = GetEdge(round.Edge);
            if (edge.StartVertex is not { } start || edge.EndVertex is not { } end) return null;
            if (start == end && edge.CurveLabel is Circle3d && !ring.HasValue) ring = round;
            else if (start != end && IsAffineBooleanEdge(edge.Curve) && !straight.HasValue) straight = round;
            else return null;
        }
        if (straight.HasValue && _faces.Length != 10) return null;
        var current = this;
        var newFaces = new List<BrepFaceId>();
        if (straight is { } front)
        {
            // The four rail imprints use the ordinary piecewise model tolerance, bounded by this stock's tolerance.
            var imprintTolerance = Math.Max(tolerance, Math.Min(1e-6, Tolerance));
            if (RoundBoxEdgePiecewise(front, imprintTolerance, token, out var made) is not { } rounded) return null;
            current = rounded;
            newFaces.Add(made);
        }
        if (ring is { } hole)
        {
            if (GetEdge(hole.Edge).CurveLabel is not Circle3d before) return null;
            if (straight is { } along && along.Radius != hole.Radius) return null;
            var supports = Enumerable.Range(0, current._faces.Length).Where(i => current._faces[i].Loops.Length == 2)
                .Select(i => current.ReadIndependentRoundAttachment(new(i), Math.Max(tolerance, Tolerance))).ToArray();
            var bore = supports.FirstOrDefault(s => s is { ProjectsOut: false });
            var boss = supports.FirstOrDefault(s => s is { ProjectsOut: true });
            if (bore is null || boss is null || bore.Outward.Dot(boss.Outward) > -1 + 1e-12 ||
                current.GetFace(bore.Wall).SurfaceLabel is not CylinderFaceLabel ||
                current.GetLoop(current.GetFace(bore.Support).Loops[1]).Edges is not [{ Edge: var joint }] ||
                current.GetEdge(joint) is not { CurveLabel: Circle3d after, StartVertex: { } aperture } cup || aperture != cup.EndVertex ||
                after != before || current == this && joint != hole.Edge) return null;
            if (!ExactRoundBuilder.TryInsertCircularRound(current, joint, hole.Radius, out var rounded, out var made, tolerance) ||
                !rounded.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
                !rounded.CheckOutwardSolid(cancellationToken: token).IsOutward) return null;
            current = rounded;
            newFaces.Add(made);
        }
        added = newFaces.OrderBy(id => id.Index).ToArray();
        return current;
    }
}
