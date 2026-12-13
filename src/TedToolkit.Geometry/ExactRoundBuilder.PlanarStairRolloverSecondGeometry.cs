// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the upper planar exit of blend_corner/rollover for the convex-first stair.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal sealed record ThreeEdgeStairJoint(BSplineCurve Curve, BSplineCurve TorusParameters, BSplineCurve CylinderParameters);

    internal sealed record ThreeEdgeStairSecondGeometry(SurfaceSplineForm Torus, SurfaceSplineForm Straight,
        PlanarLedgeRolloverSection Cliff, PlanarLedgeRolloverSection Front, ThreeEdgeStairJoint ConvexJoint,
        ThreeEdgeStairJoint StraightJoint, BrepFaceId Ledge, BrepFaceId CliffId, BrepFaceId FrontId, BrepFaceId Convex,
        BrepEdgeId TopRail, double TopStation, BrepEdgeId SideRail, double SideStation, BrepEdgeId Seam, double SeamStation);

    private sealed record ThreeEdgeStairSecondSite(BrepFaceId Ledge, BrepFaceId Cliff, BrepFaceId Front, BrepFaceId Convex,
        BrepEdgeId TopRail, BrepEdgeId SideRail, BrepEdgeId Seam, BrepVertexId TopVertex, BrepVertexId SideVertex,
        Point3d FarPoint, Frame3d Cylinder, double Radius, double StraightLength);

    internal static bool TryPrepareThreeEdgeStairSecond(Brep body, BrepEdgeRound first, BrepEdgeRound second, double tolerance,
        CancellationToken token, [NotNullWhen(true)] out ThreeEdgeStairSecondGeometry? geometry)
    {
        geometry = null;
        token.ThrowIfCancellationRequested();
        if ((body.Faces.Length, body.Edges.Length, body.Vertices.Length, body.Loops.Length, body.Shells.Length) !=
            (9, 21, 14, 9, 2) || body.GetMaterialCensus() != (1, 0) || first.Edge == second.Edge ||
            (uint)first.Edge.Index >= (uint)body.Edges.Length || (uint)second.Edge.Index >= (uint)body.Edges.Length ||
            !(tolerance > 0 && double.IsFinite(tolerance) && first.Radius == second.Radius &&
              first.Radius > 8 * tolerance && double.IsFinite(2 * first.Radius)))
            return false;

        try
        {
            var reach = Math.Min(tolerance / 16, Math.BitIncrement(CertifiedGeometry.Gamma(1024) *
                Math.Max(1, body.Vertices.ToArray().Max(vertex => vertex.Point.MaximumMagnitude))));
            if (!(reach > 0) || !TryReadThreeEdgeStairSecondSite(body, first.Edge, second.Edge, first.Radius,
                    reach, tolerance, token, out var site))
                return false;

            var radius = site.Radius;
            var away = site.Cylinder.ZAxis;
            var up = site.Cylinder.XAxis;
            var inward = site.Cylinder.YAxis.Scale(-1);
            var frame = site.Cylinder.Translate(away.Scale(radius));
            var torus = SurfaceSplineForm.Create(new TorusFaceLabel(frame, 2 * radius, radius, -Math.PI),
                new(0, 0, Math.PI / 2, Math.PI / 2));
            var limits = torus.ModeledDomain;
            var rise = radius * Math.Sqrt(3);
            var exit = torus.ToSplineParameters(new(Math.PI / 6, Math.PI / 2));
            var frontRange = new ParameterInterval(limits.U.Min, exit.X);
            var frontCurve = torus.Spline.CreateIsoCurveAtV(exit.Y).Extract(frontRange);
            var frontUv = StairSectionParameters(frontRange, new(frontRange.Min, exit.Y), exit);
            var cliff = body.GetFace(site.Cliff);
            var front = body.GetFace(site.Front);
            if (!TryCertifyThreeEdgeStairPlaneSection(frontCurve, frontUv, torus, front, reach, tolerance, token, out var frontSection) ||
                !TryFitThreeEdgeStairCliffSection(torus, cliff, frontCurve.ControlPoints[^1], exit, rise,
                    reach, tolerance, token, out var cliffSection))
                return false;

            var q = cliffSection.Curve.ControlPoints[0];
            var s = cliffSection.Curve.ControlPoints[^1];
            var h = torus.Spline.Evaluate(limits.U.Min, limits.V.Min);
            if (!TryReadThreeEdgeStairStation(body, site.TopRail, h, reach, out var topStation) ||
                !TryReadThreeEdgeStairStation(body, site.SideRail, q, reach, out var sideStation) ||
                !TryReadThreeEdgeStairStation(body, site.Seam, s, reach, out var seamStation) ||
                !ProvesThreeEdgeStairUpperExit(body, site, cliffSection, frontSection, tolerance, token))
                return false;

            if (!Frame3d.TryCreateFromStep(h.Along(up, radius), inward, up.Scale(-1), out var straightFrame))
                return false;
            var straight = SurfaceSplineForm.Create(new CylinderFaceLabel(straightFrame, radius),
                new(0, 0, Math.PI / 2, site.StraightLength));
            if (!NearBoreRollover(straight.Spline.Evaluate(straight.ModeledDomain.U.Min, straight.ModeledDomain.V.Max),
                    site.FarPoint.Along(away, radius), reach) ||
                !TryReadThreeEdgeStairConvexJoint(body, site, torus, topStation, sideStation, reach, tolerance, token,
                    out var convexJoint) || !TryReadThreeEdgeStairStraightJoint(torus, straight, tolerance, token, out var straightJoint))
                return false;

            geometry = new(torus, straight, cliffSection, frontSection, convexJoint, straightJoint,
                site.Ledge, site.Cliff, site.Front, site.Convex, site.TopRail, topStation, site.SideRail, sideStation, site.Seam, seamStation);
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }

    private static bool TryReadThreeEdgeStairSecondSite(Brep body, BrepEdgeId first, BrepEdgeId second, double radius, double reach,
        double tolerance, CancellationToken token, [NotNullWhen(true)] out ThreeEdgeStairSecondSite? site)
    {
        site = null;
        if (body.GetEdge(first).CurveLabel is Circle3d)
            (first, second) = (second, first);
        var line = body.GetEdge(first);
        var rib = body.GetEdge(second);
        if (line is not { CurveLabel: null, StartVertex: { } a, EndVertex: { } b } ||
            rib is not { CurveLabel: Circle3d authored, StartVertex: { } c, EndVertex: { } d } ||
            new[] { a, b }.Intersect([c, d]).ToArray() is not [var topVertex] ||
            !TryReadOpenCircle(rib, reach, out var circle, out var sweep) ||
            !NearBoreRollover(circle.Center, authored.Center, reach) ||
            Math.Abs(radius - authored.Radius) > reach || Math.Abs(radius - circle.Radius) > reach ||
            Math.Abs(sweep - Math.PI / 2) * radius > reach ||
            !TryReadStairPair(body, first, out var lineOwners) || !TryReadStairPair(body, second, out var ribOwners) ||
            lineOwners.Intersect(ribOwners).ToArray() is not [var front] ||
            body.GetFace(front).Plane is not { } frontPlane)
            return false;

        var ledge = lineOwners.Single(id => id != front);
        var convex = ribOwners.Single(id => id != front);
        var source = body.GetFace(convex);
        var sideVertex = c == topVertex ? d : c;
        var farVertex = a == topVertex ? b : a;
        if (ledge == convex || source.SurfaceLabel is not CylinderFaceLabel { Frame: var cylinder, Radius: var oldRadius } ||
            source.Surface.RecognizeAnalyticSupport(reach) is not CylinderSurface3d recognized ||
            Math.Abs(oldRadius - radius) > reach || Math.Abs(recognized.Radius - radius) > reach ||
            !NearBoreRollover(cylinder.Origin, authored.Center, reach) ||
            body.GetFace(ledge).Plane is not { } ledgePlane ||
            !ReadOther(body, convex, second, topVertex, out var topRail) ||
            !ReadOther(body, convex, second, sideVertex, out var sideRail) ||
            !TryReadStairPair(body, sideRail, out var cliffOwners) || !cliffOwners.Contains(convex) ||
            !ReadOther(body, front, second, sideVertex, out var seam))
            return false;

        var cliff = cliffOwners.Single(id => id != convex);
        if (cliff == ledge || cliff == front || body.GetFace(cliff).Plane is not { } cliffPlane ||
            !HasBoreLedgePair(body, topRail, convex, ledge) || !HasBoreLedgePair(body, seam, cliff, front) ||
            !HasOnly(topVertex, [first, second, topRail]) || !HasOnly(sideVertex, [second, sideRail, seam]) ||
            !new[] { ledge, cliff, front, convex }.All(id => HasSimpleBoreLedgeLoop(body, id)))
            return false;

        var top = body.GetVertex(topVertex).Point;
        var side = body.GetVertex(sideVertex).Point;
        var far = body.GetVertex(farVertex).Point;
        var up = cylinder.XAxis;
        var away = cylinder.ZAxis;
        var outward = cylinder.YAxis;
        var run = far.OffsetFrom(top);
        var length = -run.Dot(outward);
        if (recognized.Frame.ZAxis.Cross(away).Length > AngularRoundoff ||
            recognized.Frame.Origin.OffsetFrom(cylinder.Origin).Cross(away).Length > reach ||
            !NearBoreRollover(top, cylinder.Origin.Along(up, radius), reach) ||
            !NearBoreRollover(side, cylinder.Origin.Along(outward, radius), reach) ||
            !LiesInPlane(ledgePlane, top, up) || !LiesInPlane(cliffPlane, side, outward) || !LiesInPlane(frontPlane, top, away) ||
            !(length > 8 * tolerance) || run.Add(outward.Scale(length)).Length > reach ||
            !LeavesAsStraight(topRail, topVertex, away, radius) || !LeavesAsStraight(sideRail, sideVertex, away, radius) ||
            !LeavesAsStraight(seam, sideVertex, up, radius * Math.Sqrt(3)) || !LeavesAsStraight(first, topVertex, outward.Scale(-1), 0) ||
            !(body.GetEdgeConvexityAtVertex(first, topVertex, 1e-6) is false &&
              body.GetEdgeConvexityAtVertex(first, farVertex, 1e-6) is false &&
              body.GetEdgeConvexityAtVertex(second, topVertex, 1e-6) is false &&
              body.GetEdgeConvexityAtVertex(second, sideVertex, 1e-6) is false) ||
            !Leaving(rib, topVertex).TryNormalizeDirection(out var tangent) ||
            tangent.Subtract(outward).Length > AngularRoundoff)
            return false;

        foreach (var id in new[] { first, second, topRail, sideRail, seam })
            if (!HasCertifiedTwoOwnerTrims(body, id, tolerance, requireSameClock: true, token))
                return false;

        site = new(ledge, cliff, front, convex, topRail, sideRail, seam, topVertex, sideVertex, far, cylinder, radius, length);
        return true;

        bool LiesInPlane(PlanarSurface3d plane, Point3d point, Vector3d expectedNormal) =>
            TryReadPlaneNormal(plane, out var normal) && normal.Cross(expectedNormal).Length <= AngularRoundoff &&
            Math.Abs(point.OffsetFrom(plane.Origin).Dot(normal)) <= reach;

        bool LeavesAsStraight(BrepEdgeId id, BrepVertexId vertex, Vector3d direction, double inset)
        {
            var edge = body.GetEdge(id);
            if (edge is not { StartVertex: { } start, EndVertex: { } end } || start == end)
                return false;
            var p = body.GetVertex(start).Point;
            var q = body.GetVertex(end).Point;
            var delta = start == vertex ? q.OffsetFrom(p) : p.OffsetFrom(q);
            var distance = delta.Dot(direction);
            return distance - inset > 8 * tolerance && delta.Subtract(direction.Scale(distance)).Length <= reach &&
                BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval) is not null && FollowsBoxSegment(edge, p, q, reach);
        }

        bool HasOnly(BrepVertexId vertex, BrepEdgeId[] ids) => Enumerable.Range(0, body.Edges.Length)
            .Where(index => TouchesBoreLedgeVertex(body.Edges[index], vertex)).Select(index => new BrepEdgeId(index)).ToHashSet().SetEquals(ids);

        static Vector3d Leaving(BrepEdge edge, BrepVertexId vertex) => edge.StartVertex == vertex
            ? edge.Curve.EvaluateJet(edge.Interval.Min, SplineKnotSide.Right).FirstDerivative
            : edge.Curve.EvaluateJet(edge.Interval.Max, SplineKnotSide.Left).FirstDerivative.Scale(-1);

        static bool ReadOther(Brep source, BrepFaceId face, BrepEdgeId selected, BrepVertexId vertex, out BrepEdgeId other)
        {
            other = default;
            if (source.GetFaceEdgeIds(face).Where(id => id != selected && TouchesBoreLedgeVertex(source.GetEdge(id), vertex)).ToArray()
                is not [var candidate])
                return false;
            other = candidate;
            return true;
        }
    }

    private static bool TryReadStairPair(Brep body, BrepEdgeId edge, out BrepFaceId[] owners)
    {
        owners = [];
        if (body.GetRadialEdgeUses(edge) is not [var first, var second] || first.Face == second.Face)
            return false;
        owners = [first.Face, second.Face];
        return true;
    }

    private static bool TryReadThreeEdgeStairStation(Brep body, BrepEdgeId edge, Point3d point, double reach, out double station)
    {
        station = 0;
        var clock = body.GetEdge(edge).Interval;
        if (body.ClosestPointOnEdge(edge, point, 0) is not { EdgeParameter: { } t, Distance: var distance } ||
            !(clock.Min < t && t < clock.Max && distance <= reach))
            return false;
        station = t;
        return true;
    }

    private static bool TryFitThreeEdgeStairCliffSection(SurfaceSplineForm torus, BrepFace owner, Point3d exitPoint, Point2d exit,
        double rise, double reach, double tolerance, CancellationToken token, [NotNullWhen(true)] out PlanarLedgeRolloverSection? section)
    {
        section = null;
        var label = (TorusFaceLabel)torus.Label;
        var frame = label.Frame;
        var radius = label.MinorRadius;
        var bounds = torus.ModeledDomain;
        for (var spans = 16; spans <= 128; spans *= 2)
        {
            var points = new Point3d[3 * spans + 1];
            var parameters = new Point3d[points.Length];
            points[0] = torus.Spline.Evaluate(bounds.U.Max, bounds.V.Min);
            parameters[0] = EmbedBoreRolloverUv(new(bounds.U.Max, bounds.V.Min));
            points[^1] = exitPoint;
            parameters[^1] = EmbedBoreRolloverUv(exit);
            for (var i = 1; i < points.Length - 1; i++)
            {
                token.ThrowIfCancellationRequested();
                var ruler = rise * (i / (3d * spans));
                var rho = double.Hypot(radius, ruler);
                // Factor rho - radius at the tangency; the graph remains regular at Q.
                var height = ruler * Math.Sqrt((label.MajorRadius + radius - rho) / (rho + radius));
                var point = frame.Origin.Along(frame.YAxis, radius).Along(frame.XAxis, ruler).Along(frame.ZAxis, -height);
                points[i] = point;
                parameters[i] = EmbedBoreRolloverUv(ReadBoreRolloverTorusUv(torus, point, reach));
            }

            var curve = FitBoreRolloverCubics(points, spans);
            var fitted = FitBoreRolloverCubics(parameters, spans);
            var controls = fitted.ControlPoints.ToArray();
            for (var i = 0; i < controls.Length; i++)
                controls[i] = EmbedBoreRolloverUv(bounds.Clamp(new(controls[i].X, controls[i].Y)));
            var uv = BSplineCurve.FromControlNet(fitted.Degree, controls, fitted.Knots);
            if (TryCertifyThreeEdgeStairPlaneSection(curve, uv, torus, owner, reach, tolerance, token, out section))
                return true;
        }
        return false;
    }

    private static bool TryCertifyThreeEdgeStairPlaneSection(BSplineCurve curve, BSplineCurve torusUv, SurfaceSplineForm torus,
        BrepFace owner, double reach, double tolerance, CancellationToken token, [NotNullWhen(true)] out PlanarLedgeRolloverSection? section)
    {
        section = null;
        if (owner.Plane is not { } plane || owner.ModeledDomain is not { } bounds ||
            !ProvesBoreRolloverLift(curve, torusUv, torus.Spline, tolerance, token))
            return false;

        var controls = new Point3d[curve.ControlPoints.Length];
        for (var i = 0; i < controls.Length; i++)
        {
            var uv = plane.GetParameters(curve.ControlPoints[i]);
            var clamped = bounds.Clamp(uv);
            if (!NearBoreRollover(plane.Evaluate(clamped.X, clamped.Y), curve.ControlPoints[i], reach))
                return false;
            controls[i] = EmbedBoreRolloverUv(clamped);
        }
        var originalUv = BSplineCurve.FromControlNet(curve.Degree, controls, curve.Knots, curve.Weights);
        if (!ProvesBoreRolloverLift(curve, originalUv, owner.Surface, tolerance / 8, token))
            return false;
        section = new(curve, torusUv, originalUv, owner);
        return true;
    }

    private static bool ProvesThreeEdgeStairUpperExit(Brep body, ThreeEdgeStairSecondSite site, PlanarLedgeRolloverSection cliff,
        PlanarLedgeRolloverSection front, double tolerance, CancellationToken token)
    {
        var frontTrims = CertifiedFaceTrims.TryCreate(body, front.Owner, cancellationToken: token);
        var q = cliff.Curve.ControlPoints[0];
        var s = cliff.Curve.ControlPoints[^1];
        return frontTrims is not null && s == front.Curve.ControlPoints[^1] &&
            BoreLedgeEndpointIsIsolated(body, cliff.Owner, BoreLedgeSpliceEnd.On(site.SideRail), q, tolerance, token) &&
            BoreLedgeEndpointIsIsolated(body, cliff.Owner, BoreLedgeSpliceEnd.On(site.Seam), s, tolerance, token) &&
            BoreLedgeEndpointIsIsolated(body, front.Owner, BoreLedgeSpliceEnd.On(site.Seam), s, tolerance, token) &&
            ClearsThreeEdgeStairCliff(body, site, cliff.OwnerParameters, tolerance, token) &&
            BoreLedgeCurveOccupiesSide(new(front.Owner), frontTrims, front.OwnerParameters,
                new(front.Curve.DomainStart, front.Curve.DomainEnd), inside: true, start: null, end: s, tolerance, token);
    }

    private static bool ClearsThreeEdgeStairCliff(Brep body, ThreeEdgeStairSecondSite site, BSplineCurve curve, double tolerance,
        CancellationToken token)
    {
        var box = Bounds2d.Empty;
        var controls = curve.ControlPoints;
        foreach (var point in controls)
            box = box.Include(new(point.X, point.Y));
        if (!curve.Weights.IsEmpty && curve.Weights.ToArray().Any(weight => !(weight > 0)))
            return false;

        // The exit is tangent to the original seam's plane. A hull test in its authored
        // constant parameter proves separation up to the endpoint without a tolerance collar.
        var loop = body.GetLoop(body.GetFace(site.Cliff).Loops[0]);
        for (var i = 0; i < loop.TrimCount; i++)
        {
            token.ThrowIfCancellationRequested();
            var trim = loop.GetTrim(i);
            if (trim.Edge is not { } id)
                return false;
            var edge = body.GetEdge(id);
            if (id == site.Seam || id == site.SideRail)
            {
                var isSeam = id == site.Seam;
                var at = isSeam ? controls[^1] : controls[0];
                var other = isSeam ? controls[0] : controls[^1];
                if (BrepCurveGeometry.ReadExactAffineSpline(trim.ParameterCurve, edge.Interval) is not { } line ||
                    !(Separates(line, at.X, other.X, isSeam, u: true) || Separates(line, at.Y, other.Y, isSeam, u: false)))
                    return false;
                continue;
            }
            if (!CertifiedCurveSegments.TryReadProfile(trim.ParameterCurve, edge.Interval, out var nets) || nets.Count == 0)
                return false;
            foreach (var net in nets)
                if (!TryReadBoreLedgeControlBox(net, out var remote) || box.TryIntersect(remote, out _))
                    return false;
        }

        var middle = curve.Evaluate(double.Lerp(curve.DomainStart, curve.DomainEnd, .5));
        return body.ClassifyFaceUv(site.Cliff, new(middle.X, middle.Y), tolerance).Location == BrepFacePointLocation.Outside;

        bool Separates(BSplineCurve line, double boundary, double other, bool atEnd, bool u)
        {
            if (other == boundary || line.ControlPoints.ToArray().Any(point => Coordinate(point) != boundary))
                return false;
            var direction = Math.Sign(other - boundary);
            var projected = curve.ControlPoints;
            var allowed = atEnd ? projected.Length - 1 : 0;
            for (var j = 0; j < projected.Length; j++)
                if (j != allowed && !(direction * (Coordinate(projected[j]) - boundary) > 0))
                    return false;
            return true;

            double Coordinate(Point3d point) => u ? point.X : point.Y;
        }
    }

    private static bool TryReadThreeEdgeStairConvexJoint(Brep body, ThreeEdgeStairSecondSite site, SurfaceSplineForm torus,
        double topStation, double sideStation, double reach, double tolerance, CancellationToken token,
        [NotNullWhen(true)] out ThreeEdgeStairJoint? joint)
    {
        joint = null;
        var original = body.GetFace(site.Convex).Surface;
        var limits = torus.ModeledDomain;
        var curve = torus.Spline.CreateIsoCurveAtV(limits.V.Min);
        var range = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
        var uv = StairSectionParameters(range, limits.Min, new(limits.U.Max, limits.V.Min));
        var start = ReadUv(site.TopRail, topStation);
        var end = ReadUv(site.SideRail, sideStation);
        if (Math.Abs(start.X - end.X) > reach || !(end.Y > start.Y) ||
            !NearBoreRollover(original.Evaluate(start.X, start.Y), curve.ControlPoints[0], reach) ||
            !NearBoreRollover(original.Evaluate(end.X, end.Y), curve.ControlPoints[^1], reach))
            return false;

        var heldUv = StairSectionParameters(range, start, end);
        if (!ProvesBoreRolloverLift(curve, uv, torus.Spline, tolerance, token) ||
            !ProvesBoreRolloverLift(curve, heldUv, original, tolerance, token))
            return false;
        joint = new(curve, uv, heldUv);
        return true;

        Point2d ReadUv(BrepEdgeId id, double station)
        {
            var use = body.GetRadialEdgeUses(id).ToArray().Single(item => item.Face == site.Convex);
            var loop = body.GetLoop(body.GetFace(site.Convex).Loops[use.LoopIndex]);
            var point = loop.GetTrim(use.TrimIndex).ParameterCurve.Evaluate(station);
            return new(point.X, point.Y);
        }
    }

    private static bool TryReadThreeEdgeStairStraightJoint(SurfaceSplineForm torus, SurfaceSplineForm straight, double tolerance,
        CancellationToken token, [NotNullWhen(true)] out ThreeEdgeStairJoint? joint)
    {
        joint = null;
        var a = torus.ModeledDomain;
        var b = straight.ModeledDomain;
        var curve = torus.Spline.CreateIsoCurveAtU(a.U.Min);
        var range = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
        var torusUv = StairSectionParameters(range, a.Min, new(a.U.Min, a.V.Max));
        var straightUv = StairSectionParameters(range, b.Min, new(b.U.Max, b.V.Min));
        if (!ProvesBoreRolloverLift(curve, torusUv, torus.Spline, tolerance, token) ||
            !ProvesBoreRolloverLift(curve, straightUv, straight.Spline, tolerance, token))
            return false;
        joint = new(curve, torusUv, straightUv);
        return true;
    }

    private static BSplineCurve StairSectionParameters(ParameterInterval range, Point2d from, Point2d to) =>
        new(1, [EmbedBoreRolloverUv(from), EmbedBoreRolloverUv(to)], [range.Min, range.Min, range.Max, range.Max]);
}
