// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the continued footprint and upright test in fillet_executive/session/keep_features.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal bool TryReadTiltedBossUnderStraightRound(BrepEdgeRound round, CancellationToken token,
        out BrepFaceId support, out BrepFaceId wall)
    {
        support = wall = default;
        if (_faces.Length != 8 || _edges.Length > 256 || GetMaterialCensus() != (1, 0) || !IsManifoldSolid)
            return false;
        var guide = GetEdge(round.Edge);
        if (!IsAffineBooleanEdge(guide.Curve) || GetRadialEdgeUses(round.Edge) is not [var a, var b] ||
            a.Face == b.Face || a.LoopIndex != 0 || b.LoopIndex != 0)
            return false;
        if (GetFace(a.Face).Loops.Length != 2) (a, b) = (b, a);
        var top = GetFace(a.Face);
        var side = GetFace(b.Face);
        if (top.Loops.Length != 2 || side.Loops.Length != 1 ||
            ReadJoinPlane(top) is null || ReadJoinPlane(side) is null ||
            !TryReadChamferFaceSides(a.Face, b.Face, out var topSide, out var sideSide) ||
            !TryGetEdgeUseBinormal(a, guide.Interval.Midpoint, topSide, out var topFrame, projectWhenTrimMissing: true) ||
            !TryGetEdgeUseBinormal(b, guide.Interval.Midpoint, sideSide, out var sideFrame, projectWhenTrimMissing: true) ||
            topFrame.Binormal.Dot(sideFrame.FaceNormal) > -1 + 1e-12 ||
            sideFrame.Binormal.Dot(topFrame.FaceNormal) > -1 + 1e-12)
            return false;

        var origin = guide.Curve.Evaluate(guide.Interval.Min);
        var end = guide.Curve.Evaluate(guide.Interval.Max, SplineKnotSide.Left);
        if (!end.OffsetFrom(origin).TryGetLengthAndDirection(out var length, out var along)) return false;
        var margin = CertifiedGeometry.Gamma(128) * (origin.MaximumMagnitude + end.MaximumMagnitude + round.Radius + length);
        foreach (var edge in _edges) margin = Math.Max(margin, edge.Tolerance);
        foreach (var vertex in _vertices) margin = Math.Max(margin, vertex.Tolerance);
        foreach (var face in _faces) margin = Math.Max(margin, face.Tolerance);
        margin = Math.Max(margin, Tolerance);
        if (!(round.Radius > 128 * margin && length > 128 * margin) ||
            !HasBandRoom(top, topFrame.Binormal) || !HasBandRoom(side, sideFrame.Binormal))
            return false;

        var rim = GetLoop(top.Loops[1]);
        BrepFaceId? coneId = null;
        if (rim.Edges.IsEmpty) return false;
        foreach (var use in rim.Edges)
        {
            token.ThrowIfCancellationRequested();
            if (GetRadialEdgeUses(use.Edge) is not [var first, var second] ||
                (first.Face == a.Face) == (second.Face == a.Face))
                return false;
            var adjacent = first.Face == a.Face ? second.Face : first.Face;
            if (coneId is { } known && known != adjacent) return false;
            coneId = adjacent;
            var edge = GetEdge(use.Edge);
            if (edge.Curve is not BSplineCurve curve) return false;
            // The positive rational basis keeps the entire rim inside the hull of these controls.
            foreach (var point in curve.ControlPoints)
            {
                var delta = point.OffsetFrom(origin);
                if (Math.Abs(delta.Dot(topFrame.FaceNormal)) > margin ||
                    !(delta.Dot(along) > margin && delta.Dot(along) < length - margin &&
                      delta.Dot(topFrame.Binormal) > margin && delta.Dot(topFrame.Binormal) < round.Radius - margin))
                    return false;
            }
        }
        if (coneId is not { } id || GetFace(id) is not { SurfaceLabel: ConeFaceLabel cone, Loops.Length: 1 } feature ||
            !feature.NurbsForm.LiesOnAnalyticSupport(new ConeSurface3d(cone.Frame, cone.RadiusAtOrigin, cone.HalfAngleRadians)))
            return false;
        var height = 0d;
        foreach (var point in feature.NurbsForm.ControlPoints)
        {
            var z = point.OffsetFrom(origin).Dot(topFrame.FaceNormal);
            if (z < -margin) return false;
            height = Math.Max(height, z);
        }
        if (!(height > 128 * margin) || !HasTiltedWall(feature, topFrame.FaceNormal) ||
            !CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
            !CheckOutwardSolid().IsOutward)
            return false;
        support = a.Face;
        wall = id;
        return true;

        bool HasBandRoom(BrepFace face, Vector3d across)
        {
            var ring = GetLoop(face.Loops[0]);
            if (ring.Edges.Length != 4) return false;
            var mask = 0;
            var firstCorner = -1;
            var previousCorner = -1;
            double? width = null;
            foreach (var use in ring.Edges)
            {
                var edge = GetEdge(use.Edge);
                if (!IsAffineBooleanEdge(edge.Curve)) return false;
                var v = use.IsReversed ? edge.EndVertex : edge.StartVertex;
                if (v is not { } vertex) return false;
                var delta = GetVertex(vertex).Point.OffsetFrom(origin);
                var x = delta.Dot(along);
                var y = delta.Dot(across);
                var atEnd = Math.Abs(x - length) <= margin;
                if (!atEnd && Math.Abs(x) > margin) return false;
                var far = Math.Abs(y) > margin;
                if (far)
                {
                    if (!(y > round.Radius + margin) || width is { } other && Math.Abs(y - other) > margin) return false;
                    width = y;
                }
                var corner = (atEnd ? 1 : 0) + (far ? 2 : 0);
                if (previousCorner >= 0 && (previousCorner ^ corner) is not (1 or 2)) return false;
                if (firstCorner < 0) firstCorner = corner;
                previousCorner = corner;
                mask |= 1 << corner;
            }
            return mask == 15 && (previousCorner ^ firstCorner) is 1 or 2;
        }
    }

    private static bool HasTiltedWall(BrepFace face, Vector3d up)
    {
        // fillet_executive/p2.rs uses the default twenty degrees in radians as the normal-dot threshold.
        const double angleTolerance = 20 * Math.PI / 180;
        var surface = face.NurbsForm;
        var domain = face.ModeledDomain ?? surface.ActiveSurfaceBounds;
        for (var i = 0; i <= 4; ++i)
        for (var j = 0; j <= 4; ++j)
        {
            var u = double.Lerp(domain.U.Min, domain.U.Max, i / 4d);
            var v = double.Lerp(domain.V.Min, domain.V.Max, j / 4d);
            if (!surface.TryEvaluateNormal(u, v, out var normal)) return false;
            if (Math.Abs(normal.Dot(up)) > angleTolerance) return true;
        }
        return false;
    }
}
