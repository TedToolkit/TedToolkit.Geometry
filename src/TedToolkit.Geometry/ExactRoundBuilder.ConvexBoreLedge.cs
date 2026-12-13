// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the lead pass of the ledge roll-over in solidcore-ops/src/blend.rs::roll_over.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal readonly record struct ConvexBoreLedgeRound(BrepFaceId Round, BrepFaceId Top, BrepFaceId Bore,
        BrepFaceId Cliff, BrepFaceId Front, BrepEdgeId HeldSeam, BrepEdgeId TopRail, BrepEdgeId BoreRail,
        BrepEdgeId Remainder, BrepEdgeId EndRib, BrepEdgeId CliffArc);

    private readonly record struct BoreLedgeEnd(BrepVertexId Vertex, BrepFaceId TopNeighbor, BrepFaceId BoreNeighbor,
        BrepEdgeId TopEdge, BrepEdgeId BoreEdge);

    internal static bool TryRoundConvexBoreLedge(Brep body, BrepEdgeRound selection, CancellationToken token,
        [NotNullWhen(true)] out Brep? rounded, out ConvexBoreLedgeRound result)
    {
        rounded = null;
        result = default;
        token.ThrowIfCancellationRequested();
        var radius = selection.Radius;
        var limit = Math.Min(5e-7, body.Tolerance / 20);
        var endpointLimit = limit / 10;
        if (!(radius > 8 * limit && limit > 0) || body.Shells.Length != 2 || body.GetMaterialCensus() != (1, 0) ||
            !body.IsManifoldSolid || body.GetEdge(selection.Edge) is not { StartVertex: { } a, EndVertex: { } b,
                CurveLabel: null, MassAttribute: null } guide || a == b ||
            body.GetRadialEdgeUses(selection.Edge) is not [var first, var second] || first.Face == second.Face)
            return false;

        try
        {
            var top = first.Face;
            var bore = second.Face;
            if (body.GetFace(top).SurfaceLabel is CylinderFaceLabel)
                (top, bore) = (bore, top);
            if (body.GetFace(top).Plane is not { } ledge || body.GetFace(bore).SurfaceLabel is not CylinderFaceLabel label ||
                !HasSimpleBoreLedgeLoop(body, top) || !HasSimpleBoreLedgeLoop(body, bore) ||
                !TryReadBoreLedgeEnd(body, selection.Edge, top, bore, a, out var near) ||
                !TryReadBoreLedgeEnd(body, selection.Edge, top, bore, b, out var far))
                return false;
            const double smoothAngle = 1e-5;
            var cylinder = new CylinderSurface3d(label.Frame, label.Radius);
            if (body.GetEdgeConvexityAtVertex(selection.Edge, a, smoothAngle) is not true ||
                body.GetEdgeConvexityAtVertex(selection.Edge, b, smoothAngle) is not true ||
                !body.GetFace(bore).Surface.LiesOnAnalyticSupport(cylinder))
                return false;
            if (near.TopNeighbor == near.BoreNeighbor)
                (near, far) = (far, near);
            if (near.TopNeighbor == near.BoreNeighbor || far.TopNeighbor != far.BoreNeighbor ||
                new[] { top, bore, near.TopNeighbor, near.BoreNeighbor, far.TopNeighbor }.Distinct().Count() != 5 ||
                !HasSimpleBoreLedgeLoop(body, near.TopNeighbor) || !HasSimpleBoreLedgeLoop(body, near.BoreNeighbor) ||
                !HasSimpleBoreLedgeLoop(body, far.TopNeighbor) ||
                body.GetFace(near.TopNeighbor).Plane is not { } front || body.GetFace(far.TopNeighbor).Plane is not { } back ||
                body.GetFace(near.BoreNeighbor).Plane is not { } cliff || body.GetVertex(far.Vertex).MassAttribute is not null ||
                !ReadBoreLedgeIncidences(body, selection.Edge, near, far))
                return false;

            var start = body.GetVertex(near.Vertex).Point;
            var end = body.GetVertex(far.Vertex).Point;
            var axis = label.Frame.ZAxis;
            var span = end.OffsetFrom(start);
            if (!(span.Length > radius) || !FollowsBoxSegment(guide, body.GetVertex(a).Point, body.GetVertex(b).Point, endpointLimit) ||
                span.Cross(axis).Length > endpointLimit ||
                !TryReadPlaneNormal(ledge, out var topNormal) || !TryReadPlaneNormal(front, out var frontNormal) ||
                !TryReadPlaneNormal(back, out var backNormal) || !TryReadPlaneNormal(cliff, out var cliffNormal) ||
                Math.Abs(topNormal.Dot(axis)) * span.Length > endpointLimit ||
                frontNormal.Cross(axis).Length * span.Length > endpointLimit ||
                backNormal.Cross(axis).Length * span.Length > endpointLimit ||
                Math.Abs(cliffNormal.Dot(axis)) * span.Length > endpointLimit ||
                Math.Abs(Math.Abs(label.Frame.Origin.OffsetFrom(cliff.Origin).Dot(cliffNormal)) - label.Radius) > endpointLimit ||
                !BoreLedgeCliffStaysPastCap(body, near, frontNormal, start, span, endpointLimit))
                return false;

            if (!body.TryTraceRollingBallSpine(selection.Edge, radius, out var spine) ||
                !spine.TryEvaluate(guide.Interval.Midpoint, out var station))
                return false;
            var planeOffset = Math.CopySign(radius, station.Center.OffsetFrom(ledge.Origin).Dot(topNormal));
            if (!TryCreateStraightRound(new(ledge, planeOffset), new(cylinder, radius),
                    start, end, out var patch, limit) ||
                station.Center.OffsetFrom(patch.Centerline.Start.Midpoint(patch.Centerline.End)).Length > endpointLimit ||
                !BoreLedgeClearsOtherFaces(body, top, bore, near, far, patch.Surface, start, end, limit, token) ||
                !body.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid)
                return false;

            var edit = new BoreLedgeConvexEdit(body, selection.Edge, top, bore, near, far, patch, limit);
            var candidate = edit.Assemble();
            if (!candidate.IsManifoldSolid || candidate.GetMaterialCensus() != (1, 0) ||
                !candidate.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
                !candidate.CheckOutwardSolid(cancellationToken: token).IsOutward)
                return false;
            foreach (var edge in edit.EditedEdges)
            {
                token.ThrowIfCancellationRequested();
                var within = edge == near.TopEdge || edge == far.TopEdge || edge == far.BoreEdge ? body.Tolerance : limit;
                if (!candidate.TryBoundEdgeTrimGap(edge, within, out _, token))
                    return false;
            }
            token.ThrowIfCancellationRequested();
            rounded = candidate;
            result = edit.Result;
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }

    private static bool HasSimpleBoreLedgeLoop(Brep body, BrepFaceId id)
    {
        var face = body.GetFace(id);
        if (face.Loops is not [var loop] || face.ProceduralBlend is not null || face.ProceduralSweep is not null ||
            face.DraftedSurface is not null || face.OffsetDefinition is not null)
            return false;
        var boundary = body.GetLoop(loop);
        return boundary.Edges.Length == boundary.TrimCount && boundary.Edges.ToArray().Select(use => use.Edge).Distinct().Count() == boundary.TrimCount;
    }

    private static bool TryReadBoreLedgeEnd(Brep body, BrepEdgeId guide, BrepFaceId top, BrepFaceId bore,
        BrepVertexId vertex, out BoreLedgeEnd end)
    {
        end = default;
        if (!TryFind(top, out var topEdge, out var topNeighbor) || !TryFind(bore, out var boreEdge, out var boreNeighbor) ||
            topEdge == boreEdge || topNeighbor == bore || boreNeighbor == top)
            return false;
        end = new(vertex, topNeighbor, boreNeighbor, topEdge, boreEdge);
        return true;

        bool TryFind(BrepFaceId face, out BrepEdgeId edge, out BrepFaceId neighbor)
        {
            edge = default;
            neighbor = default;
            if (body.GetFaceEdgeIds(face).Where(id => id != guide && TouchesBoreLedgeVertex(body.GetEdge(id), vertex)).ToArray() is not [var id] ||
                body.GetRadialEdgeUses(id) is not [var first, var second] || first.Face == second.Face)
                return false;
            if (first.Face != face && second.Face != face)
                return false;
            edge = id;
            neighbor = first.Face == face ? second.Face : first.Face;
            return true;
        }
    }

    private static bool ReadBoreLedgeIncidences(Brep body, BrepEdgeId guide, BoreLedgeEnd near, BoreLedgeEnd far)
    {
        var nearUses = new List<BrepEdgeId>(4);
        var farUses = new List<BrepEdgeId>(3);
        for (var i = 0; i < body.Edges.Length; i++)
        {
            var edge = body.Edges[i];
            if (TouchesBoreLedgeVertex(edge, near.Vertex))
                nearUses.Add(new(i));
            if (TouchesBoreLedgeVertex(edge, far.Vertex))
                farUses.Add(new(i));
        }
        if (farUses.Count != 3 || nearUses.Count != 4 ||
            nearUses.Where(id => id != guide && id != near.TopEdge && id != near.BoreEdge).ToArray() is not [var rim] ||
            body.GetRadialEdgeUses(rim) is not [var a, var b])
            return false;
        return (a.Face == near.TopNeighbor && b.Face == near.BoreNeighbor) ||
            (b.Face == near.TopNeighbor && a.Face == near.BoreNeighbor);
    }

    private static bool BoreLedgeCliffStaysPastCap(Brep body, BoreLedgeEnd near, Vector3d normal, Point3d origin,
        Vector3d intoRound, double limit)
    {
        var outward = normal.Scale(-Math.Sign(normal.Dot(intoRound)));
        foreach (var id in body.GetFaceEdgeIds(near.BoreNeighbor))
        {
            var edge = body.GetEdge(id);
            if (BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval) is not { } curve)
                return false;
            foreach (var point in curve.ControlPoints)
                if (point.OffsetFrom(origin).Dot(outward) < -limit)
                    return false;
        }
        return true;
    }

    private static bool BoreLedgeClearsOtherFaces(Brep body, BrepFaceId top, BrepFaceId bore, BoreLedgeEnd near,
        BoreLedgeEnd far, BSplineSurface patch, Point3d guideStart, Point3d guideEnd, double limit, CancellationToken token)
    {
        if (ClearsOpenRoundFaces(body, top, bore, near.TopNeighbor, far.TopNeighbor, patch, limit,
                continuedSides: [near.BoreNeighbor]))
            return true;
        if (!patch.TryGetCertifiedPieceBounds(patch.ActiveSurfaceBounds, out var cut))
            return false;
        cut = cut.Include(guideStart).Include(guideEnd);
        var separated = new List<BrepFaceId> { near.BoreNeighbor };
        for (var i = 0; i < body.Faces.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            BrepFaceId id = new(i);
            if (id == top || id == bore || id == near.TopNeighbor || id == far.TopNeighbor || id == near.BoreNeighbor)
                continue;
            var face = body.GetFace(id);
            if (face is not { Plane: not null, SurfaceLabel: null, ProceduralBlend: null, ProceduralSweep: null, DraftedSurface: null })
                continue;
            var support = new BrepFaceSurface3d(face);
            if (CertifiedFaceTrims.TryCreate(body, face, cancellationToken: token) is not { } trims ||
                !trims.TryBoundFaceDomain(support.Domain, out var uv) || !support.TryGetCertifiedPieceBounds(uv, out var trimmed))
                continue;

            // Both boxes enclose the whole region in question. Use an outward-rounded
            // separating coordinate and reserve the held face's model tolerance.
            var margin = ((RoundedInterval)Math.Max(body.Tolerance, face.Tolerance)).TightAdd(limit).High;
            if (Separates(cut.Min.X, cut.Max.X, trimmed.Min.X, trimmed.Max.X, margin) ||
                Separates(cut.Min.Y, cut.Max.Y, trimmed.Min.Y, trimmed.Max.Y, margin) ||
                Separates(cut.Min.Z, cut.Max.Z, trimmed.Min.Z, trimmed.Max.Z, margin))
                separated.Add(id);
        }
        return separated.Count > 1 && ClearsOpenRoundFaces(body, top, bore, near.TopNeighbor, far.TopNeighbor, patch, limit,
            continuedSides: [.. separated]);

        static bool Separates(double minA, double maxA, double minB, double maxB, double margin)
        {
            var delta = new RoundedInterval(minA, maxA).TightSubtract(new RoundedInterval(minB, maxB));
            return delta.IsFinite && (delta.Low > margin || delta.High < -margin);
        }
    }

    private static bool TouchesBoreLedgeVertex(BrepEdge edge, BrepVertexId vertex) => edge.StartVertex == vertex || edge.EndVertex == vertex;
}
