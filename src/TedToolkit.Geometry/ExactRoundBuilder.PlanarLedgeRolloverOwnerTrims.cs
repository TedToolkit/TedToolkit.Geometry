// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the single-cliff branch of blend_corner/rollover/geometry.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal sealed record PlanarLedgeOwnerTrims(BSplineCurve SeamExtension, BSplineCurve CliffParameters,
        BSplineCurve FrontParameters, double FrontCrossing, double RemovedGuideParameter);

    // Prove the new sections against the original face loops. The one crossing on the front
    // belongs to the removed guide. The existing side seam is a retained attachment at the corner.
    internal static bool TryPreparePlanarLedgeOwnerTrims(Brep body, BrepFaceId cliffId, BrepFaceId frontId,
        BrepVertexId corner, BrepEdgeId concaveGuide, PlanarLedgeRolloverGeometry geometry, double tolerance,
        CancellationToken token, [NotNullWhen(true)] out PlanarLedgeOwnerTrims? proof)
    {
        proof = null;
        token.ThrowIfCancellationRequested();
        if (cliffId == frontId || !(tolerance > 0 && double.IsFinite(tolerance)))
            return false;

        try
        {
            var cliff = body.GetFace(cliffId);
            var front = body.GetFace(frontId);
            if (cliff.Loops.Length != 1 || front.Loops.Length != 1 ||
                cliff.Plane is not { } cliffPlane || front.Plane is not { } frontPlane ||
                !ReferenceEquals(cliffPlane, geometry.Cliff.Owner.Plane) ||
                !ReferenceEquals(frontPlane, geometry.Front.Owner.Plane) ||
                body.GetRadialEdgeUses(concaveGuide) is not [var first, var second] ||
                (first.Face == frontId) == (second.Face == frontId))
                return false;

            var guide = body.GetEdge(concaveGuide);
            var ledge = body.GetFace(first.Face == frontId ? second.Face : first.Face);
            if (!TouchesBoreLedgeVertex(guide, corner) || ledge.Plane is not { } ledgePlane ||
                !TryReadPlaneNormal(ledgePlane, out var ledgeNormal))
                return false;

            var w = body.GetVertex(corner).Point;
            var s = geometry.Cliff.Curve.ControlPoints[^1];
            if (s != geometry.Front.Curve.ControlPoints[^1] || s.OffsetFrom(w).Length <= 8 * tolerance ||
                !TryReadOriginalPlanarLedgeSeam(body, cliffId, frontId, corner, concaveGuide, ledgeNormal,
                    tolerance, out var seam, out var convexGuide, out var rim) ||
                !Leaving(rim).TryNormalizeDirection(out var upper) ||
                !s.OffsetFrom(w).TryNormalizeDirection(out var lower) ||
                upper.Dot(lower) > -1 + 1e-10 ||
                !ProvesGuideUse(concaveGuide, first.Face) || !ProvesGuideUse(concaveGuide, second.Face) ||
                !ProvesGuideUse(convexGuide, cliffId) || !ProvesGuideUse(seam, cliffId) || !ProvesGuideUse(rim, frontId))
                return false;

            var frontCurve = geometry.Front.Curve;
            var frontRange = new ParameterInterval(frontCurve.DomainStart, frontCurve.DomainEnd);
            var crossings = frontCurve.IntersectPlane(new Plane3d(ledgePlane.Origin, ledgeNormal), frontRange);
            if (crossings is not [{ IsRange: false, Parameters.Min: var t }] ||
                !(frontRange.Min < t && t < frontRange.Max))
                return false;

            var contact = frontCurve.Evaluate(t, SplineKnotSide.Right);
            if (!frontCurve.EvaluateJet(t, SplineKnotSide.Right).FirstDerivative.TryNormalizeDirection(out var tangent) ||
                Math.Abs(tangent.Dot(ledgeNormal)) <= 1e-5 ||
                body.ClosestPointOnEdge(concaveGuide, contact, 0) is not { Distance: var distance, EdgeParameter: { } guideStation } ||
                !(distance <= tolerance / 8 && guide.Interval.Min < guideStation && guideStation < guide.Interval.Max))
                return false;

            var crossing = BoreLedgeSpliceEnd.On(concaveGuide);
            var atCorner = BoreLedgeSpliceEnd.At(corner);
            var cliffTrims = CertifiedFaceTrims.TryCreate(body, cliff, cancellationToken: token);
            var frontTrims = CertifiedFaceTrims.TryCreate(body, front, cancellationToken: token);
            if (cliffTrims is null || frontTrims is null ||
                !BoreLedgeEndpointIsIsolated(body, front, crossing, contact, tolerance, token) ||
                !BoreLedgeEndpointIsIsolated(body, front, atCorner, w, tolerance, token) ||
                !BoreLedgeEndpointIsIsolated(body, cliff, atCorner, w, tolerance, token))
                return false;

            var rest = new ParameterInterval(t, frontRange.Max);
            var cliffRange = new ParameterInterval(geometry.Cliff.Curve.DomainStart, geometry.Cliff.Curve.DomainEnd);
            var cliffSupport = new BrepFaceSurface3d(geometry.Cliff.Owner);
            var frontSupport = new BrepFaceSurface3d(geometry.Front.Owner);
            if (!BoreLedgeCurveOccupiesSide(cliffSupport, cliffTrims, geometry.Cliff.OwnerParameters, cliffRange,
                    inside: true, start: null, end: null, tolerance, token) ||
                !BoreLedgeCurveOccupiesSide(frontSupport, frontTrims, geometry.Front.OwnerParameters, new(frontRange.Min, t),
                    inside: true, start: null, end: contact, tolerance, token) ||
                !BoreLedgeCurveOccupiesSide(frontSupport, frontTrims, geometry.Front.OwnerParameters, rest,
                    inside: false, start: contact, end: null, tolerance, token))
                return false;

            var extension = new BSplineCurve(1, [w, s], [0, 0, 1, 1]);
            var cliffParameters = ProjectLine(cliffPlane, w, s);
            var frontParameters = ProjectLine(frontPlane, w, s);
            var interval = new ParameterInterval(0, 1);
            // The common side proof grants W only to the initial cells contained in its local tolerance.
            if (!ProvesBoreRolloverLift(extension, cliffParameters, geometry.Cliff.Owner.Surface, tolerance, token) ||
                !ProvesBoreRolloverLift(extension, frontParameters, geometry.Front.Owner.Surface, tolerance, token) ||
                !BoreLedgeCurveOccupiesSide(cliffSupport, cliffTrims, cliffParameters, interval,
                    inside: true, start: w, end: null, tolerance, token) ||
                !BoreLedgeCurveOccupiesSide(frontSupport, frontTrims, frontParameters, interval,
                    inside: false, start: w, end: null, tolerance, token))
                return false;

            proof = new(extension, cliffParameters, frontParameters, t, guideStation);
            return true;

            Vector3d Leaving(BrepEdgeId id)
            {
                var edge = body.GetEdge(id);
                var end = edge.StartVertex == corner ? edge.EndVertex : edge.StartVertex;
                return body.GetVertex(end!.Value).Point.OffsetFrom(w);
            }

            bool ProvesGuideUse(BrepEdgeId id, BrepFaceId owner)
            {
                var edge = body.GetEdge(id);
                if (edge.StartVertex is not { } a || edge.EndVertex is not { } b || a == b ||
                    body.GetRadialEdgeUses(id).ToArray().Where(use => use.Face == owner).ToArray() is not [var use] ||
                    BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval) is not { } curve)
                    return false;

                var face = body.GetFace(owner);
                var trim = body.GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
                if (face.Plane is not { } plane || trim.Edge != id ||
                    BrepCurveGeometry.ReadExactAffineSpline(trim.ParameterCurve, edge.Interval) is not { } uv)
                    return false;
                var bounded = curve.Reparameterize(edge.Interval);
                uv = uv.Reparameterize(edge.Interval);
                var lifted = BSplineCurve.FromControlNet(uv.Degree,
                    uv.ControlPoints.ToArray().Select(point => plane.Evaluate(point.X, point.Y)).ToArray(), uv.Knots, uv.Weights);
                var from = body.GetVertex(a).Point;
                var to = body.GetVertex(b).Point;
                var reach = tolerance / 8;
                return FollowsBoxSegment(edge, from, to, reach) &&
                    FollowsBoxSegment(new(lifted, edge.Interval, a, b), from, to, reach) &&
                    ProvesBoreRolloverLift(bounded, uv, face.Surface, reach, token);
            }
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }

        static BSplineCurve ProjectLine(PlanarSurface3d plane, Point3d from, Point3d to) =>
            new(1, [EmbedBoreRolloverUv(plane.GetParameters(from)), EmbedBoreRolloverUv(plane.GetParameters(to))], [0, 0, 1, 1]);
    }

    private static bool TryReadOriginalPlanarLedgeSeam(Brep body, BrepFaceId cliff, BrepFaceId front, BrepVertexId corner,
        BrepEdgeId guide, Vector3d ledgeNormal, double tolerance, out BrepEdgeId originalSeam,
        out BrepEdgeId convexGuide, out BrepEdgeId frontRim)
    {
        originalSeam = convexGuide = frontRim = default;
        var cliffBoundary = body.GetFaceEdgeIds(cliff).Where(id => TouchesBoreLedgeVertex(body.GetEdge(id), corner)).ToArray();
        var frontBoundary = body.GetFaceEdgeIds(front).Where(id => TouchesBoreLedgeVertex(body.GetEdge(id), corner)).ToArray();
        if (cliffBoundary.Length != 2 || frontBoundary.Length != 2 ||
            frontBoundary.Where(id => id != guide).ToArray() is not [var rim] ||
            body.GetRadialEdgeUses(rim) is not [var first, var second] ||
            (first.Face == front) == (second.Face == front))
            return false;

        var upper = first.Face == front ? second.Face : first.Face;
        if (upper == cliff || cliffBoundary.Where(id => HasBoreLedgePair(body, id, cliff, upper)).ToArray() is not [var seam] ||
            body.GetEdge(seam) is not { StartVertex: { } a, EndVertex: { } b } edge || a == b)
            return false;

        var w = body.GetVertex(corner).Point;
        var end = body.GetVertex(a == corner ? b : a).Point;
        if (!(FollowsBoxSegment(edge, body.GetVertex(a).Point, body.GetVertex(b).Point, tolerance / 8) &&
            Math.Abs(end.OffsetFrom(w).Dot(ledgeNormal)) <= tolerance / 8 &&
            body.GetFace(upper).Plane is { } plane && body.GetFace(cliff).Plane is { } lower &&
            TryReadPlaneNormal(plane, out var upperNormal) && TryReadPlaneNormal(lower, out var lowerNormal) &&
            upperNormal.Cross(lowerNormal).Length * end.OffsetFrom(w).Length <= tolerance / 8))
            return false;
        originalSeam = seam;
        convexGuide = cliffBoundary.Single(id => id != seam);
        frontRim = rim;
        return true;
    }
}
