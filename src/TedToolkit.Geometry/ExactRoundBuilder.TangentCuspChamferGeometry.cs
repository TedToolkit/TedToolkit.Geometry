// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the held branch of fillet_geom/tangent_end_rib/certificate.rs for
// chamfer_chain_ending_at_single_branch_tangent_cusp_builds_both_hands.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal sealed record TangentCuspChamferRail(BrepFaceId Owner, BSplineCurve Curve, BSplineCurve Parameters, double LiftGap);
    internal sealed record TangentCuspChamferPiece(BrepEdgeId Guide, TangentCuspChamferRail First, TangentCuspChamferRail Second);
    internal sealed record TangentCuspChamferGeometry(BrepFaceId Top, BrepEdgeId TopFirst, BrepEdgeId TopSecond,
        BrepVertexId TopCorner, BrepVertexId FirstJoint, BrepVertexId SecondJoint, BrepVertexId Cusp,
        BrepEdgeId FirstHeld, BrepEdgeId SecondHeld, TangentCuspChamferPiece Plane, TangentCuspChamferPiece Conic,
        TangentCuspChamferPiece Terminal, RadialSurfaceIntersectionCurve TerminalOffset, double OffsetRoundoff);

    internal static bool TryPrepareTangentCuspChamferGeometry(Brep body, ReadOnlySpan<BrepEdgeId> selected, double setback,
        double tolerance, [NotNullWhen(true)] out TangentCuspChamferGeometry? geometry, CancellationToken token = default)
    {
        geometry = null;
        token.ThrowIfCancellationRequested();
        if (selected.Length != 3 || !(setback > tolerance && tolerance > 0 && double.IsFinite(setback)) ||
            (body.Faces.Length, body.Edges.Length, body.Vertices.Length, body.Loops.Length) != (9, 21, 14, 9) ||
            !body.IsManifoldSolid || body.GetMaterialCensus() != (1, 0))
            return false;

        BrepEdgeId? planarGuide = null, conicGuide = null, terminalGuide = null;
        foreach (var id in selected)
        {
            if ((uint)id.Index >= body.Edges.Length || body.GetRadialEdgeUses(id) is not [var a, var b] || a.Face == b.Face)
                return false;
            var count = (body.GetFace(a.Face).SurfaceLabel is CylinderFaceLabel ? 1 : 0) +
                (body.GetFace(b.Face).SurfaceLabel is CylinderFaceLabel ? 1 : 0);
            if (count == 0 && planarGuide is null && body.GetEdge(id).Curve is LineSegment3d)
                planarGuide = id;
            else if (count == 1 && conicGuide is null)
                conicGuide = id;
            else if (count == 2 && terminalGuide is null)
                terminalGuide = id;
            else
                return false;
        }

        if (planarGuide is not { } line || conicGuide is not { } arc || terminalGuide is not { } rib ||
            !ReadJoint(line, arc, out var firstJoint) || !ReadJoint(arc, rib, out var secondJoint) ||
            !ReadOtherEnd(line, firstJoint, out var start) || !ReadOtherEnd(rib, secondJoint, out var end) ||
            firstJoint == secondJoint || start == end || !body.TryGetChamferSupports(line, out var lineSupports) ||
            !body.TryGetChamferSupports(rib, out var ribSupports))
            return false;

        var arcUses = body.GetRadialEdgeUses(arc);
        var (bevel, cylinderA) = body.GetFace(arcUses[0].Face).SurfaceLabel is CylinderFaceLabel
            ? (arcUses[1].Face, arcUses[0].Face) : (arcUses[0].Face, arcUses[1].Face);
        if (lineSupports.First != bevel && lineSupports.Second != bevel ||
            ribSupports.First != cylinderA && ribSupports.Second != cylinderA)
            return false;
        var side = lineSupports.First == bevel ? lineSupports.Second : lineSupports.First;
        var cylinderB = ribSupports.First == cylinderA ? ribSupports.Second : ribSupports.First;
        var n = Normal(lineSupports, bevel);
        var sideNormal = Normal(lineSupports, side);
        var from = body.GetVertex(start).Point;
        var cusp = body.GetVertex(end).Point;
        var bevelFace = body.GetFace(bevel);
        var aFace = body.GetFace(cylinderA);
        var bFace = body.GetFace(cylinderB);
        var scale = Math.Max(1, body.Vertices.ToArray().Max(vertex => vertex.Point.MaximumMagnitude));
        var roundoff = Math.BitIncrement(CertifiedGeometry.Gamma(256) * scale);
        if (!(roundoff <= tolerance / 64) || aFace.SurfaceLabel is not CylinderFaceLabel aLabel ||
            bFace.SurfaceLabel is not CylinderFaceLabel bLabel ||
            !AffineSurfaceChart.TryCreate(bevelFace.Surface, out var bevelChart) ||
            !AffineSurfaceChart.TryCreate(body.GetFace(side).Surface, out _) ||
            !TryReadOpenCap(body, side, bevel, line, start, out var top) ||
            !AffineSurfaceChart.TryCreate(body.GetFace(top.Id).Surface, out var topChart) ||
            !ReadSharedBoundary(side, cylinderA, out var firstHeld) ||
            !ReadSharedBoundary(bevel, cylinderB, out var secondHeld))
            return false;

        var aFrame = aLabel.Frame;
        var bFrame = bLabel.Frame;
        var x = aFrame.XAxis;
        var direction = aFrame.YAxis;
        // These authored quarter-turn charts have the same radial generator and
        // perpendicular rulings. The exact axis separation is the old radius difference.
        var separation = bFrame.Origin.OffsetFrom(aFrame.Origin).Dot(x);
        var radiusA = aLabel.Radius - setback;
        var radiusB = radiusA - separation;
        var c = n.Dot(x);
        var s = n.Dot(bFrame.YAxis);
        var aAxis = cusp.Along(x, -aLabel.Radius);
        var bAxis = cusp.Along(x, -bLabel.Radius);
        var oldRib = body.GetEdge(rib);
        var cuspAtStart = oldRib.StartVertex == end;
        var oldCuspStation = cuspAtStart ? oldRib.Interval.Min : oldRib.Interval.Max;
        var oldCuspSide = cuspAtStart ? SplineKnotSide.Right : SplineKnotSide.Left;
        var probe = oldRib.Curve.Evaluate(oldRib.Interval.Midpoint);
        if (!(radiusA > radiusB && radiusB > 8 * tolerance && separation == aLabel.Radius - bLabel.Radius &&
              radiusA - radiusB == separation) ||
            x != bFrame.XAxis || aFrame.ZAxis.Dot(bFrame.ZAxis) != 0 || direction != sideNormal ||
            !(c > .1 && s > .1 && Math.Abs(n.Dot(bFrame.ZAxis)) <= AngularRoundoff) ||
            !OnAxis(aAxis, aFrame) || !OnAxis(bAxis, bFrame) ||
            !ProvesHeldContact(rib, oldCuspStation, oldCuspSide, cusp) ||
            !(Normal(ribSupports, cylinderA).Dot(Radial(probe, aFrame)) > 0 &&
              Normal(ribSupports, cylinderB).Dot(Radial(probe, bFrame)) > 0) ||
            Math.Abs(radiusB - (bLabel.Radius - setback)) > roundoff)
            return false;

        if (!aFace.NurbsForm.LiesOnAnalyticSupport(new CylinderSurface3d(aFrame, aLabel.Radius)) ||
            !bFace.NurbsForm.LiesOnAnalyticSupport(new CylinderSurface3d(bFrame, bLabel.Radius)))
            return false;
        foreach (var id in new[] { line, arc, rib, firstHeld, secondHeld, top.First, top.Second })
            if (!HasCertifiedTwoOwnerTrims(body, id, tolerance, requireSameClock: true, token))
                return false;

        try
        {
            var offsetA = new CylinderSurface3d(aFrame, radiusA);
            var offsetB = new CylinderSurface3d(bFrame, radiusB);
            var mapA = Brep.CreateRadialScale(aFrame, aLabel.Radius / radiusA);
            var mapB = Brep.CreateRadialScale(bFrame, bLabel.Radius / radiusB);
            var beta = Math.Atan2(s, c);
            var localX = separation + radiusB * c;
            if (!(localX > 0 && localX < radiusA - roundoff))
                return false;
            var localY = Math.Sqrt((radiusA - localX) * (radiusA + localX));
            var alpha = Math.Atan2(localY, localX);
            var join = bAxis.Along(n, radiusB).Along(direction, localY);
            var joinA = mapA.Transform(join);
            var joinB = join.Along(n, setback);
            if (!Same(joinB, mapB.Transform(join)) ||
                !Same(joinB, body.GetEdge(secondHeld).Curve.Evaluate(FindHeldStation(secondHeld, joinB))))
                return false;

            var planeOffset = new PlanarSurface3d(bevelChart.Frame.Origin.Along(n, -setback), bevelChart.Frame.XAxis, bevelChart.Frame.YAxis);
            var generator = aAxis.Along(direction, radiusA);
            var axis = aFrame.ZAxis;
            var capCenter = generator.Along(axis, planeOffset.Origin.OffsetFrom(generator).Dot(n) / axis.Dot(n));
            var capA = mapA.Transform(capCenter);
            var capB = capCenter.Along(n, setback);
            if (!Same(capA, body.GetEdge(firstHeld).Curve.Evaluate(FindHeldStation(firstHeld, capA))))
                return false;

            var topNormal = topChart.Frame.ZAxis;
            var tangentA = sideNormal.Cross(topNormal);
            var tangentB = n.Cross(topNormal);
            var topA = from.Along(tangentA, -setback / n.Dot(tangentA));
            var topB = from.Along(tangentB, -setback / sideNormal.Dot(tangentB));
            if (!Same(topA, body.GetEdge(top.First).Curve.Evaluate(FindHeldStation(top.First, topA))) ||
                !Same(topB, body.GetEdge(top.Second).Curve.Evaluate(FindHeldStation(top.Second, topB))))
                return false;

            var reach = 4 * scale;
            var height = aAxis.OffsetFrom(aFrame.Origin).Dot(axis);
            var secondHeight = bAxis.OffsetFrom(bFrame.Origin).Dot(bFrame.ZAxis);
            var aBox = new Bounds2d(new ParameterInterval(0, Math.PI / 2),
                new ParameterInterval(height, height + radiusB * bFrame.YAxis.Dot(axis)));
            var bBox = new Bounds2d(new ParameterInterval(0, beta),
                new ParameterInterval(secondHeight, secondHeight + radiusA * direction.Dot(bFrame.ZAxis)));
            var crossing = SurfaceIntersections.IntersectCylinders(offsetA, aBox, offsetB, bBox, tolerance / 8);
            var open = SurfaceIntersections.IntersectCylinderPlane(offsetA,
                new(new ParameterInterval(alpha, Math.PI / 2), new ParameterInterval(height - reach, height + reach)), planeOffset,
                new(-reach, -reach, reach, reach), tolerance / 8);
            if (crossing.Curves is not [var last] || !crossing.Points.IsEmpty || !crossing.Overlaps.IsEmpty ||
                open.Curves is not [var mid] || !open.Points.IsEmpty ||
                last.LiftDeviationBound > tolerance / 8 || mid.PlaneLiftDeviationBound > tolerance / 8 ||
                !Same(last.Curve.Evaluate(last.Curve.DomainStart), cusp.Along(x, -setback)) ||
                !Same(last.Curve.Evaluate(last.Curve.DomainEnd), join))
                return false;

            if (!Ready(line, Segment(topA, capA), Segment(topB, capB), side, bevel, out var straight) ||
                !MapCurve(mid.Curve, mapA, capA, joinA, out var middleA) ||
                !MapCurve(mid.Curve, Transform3d.Identity.Translate(n.Scale(setback)), capB, joinB, out var middleB) ||
                !Ready(arc, middleA, middleB, cylinderA, bevel, out var conic) ||
                !MapCurve(last.Curve, mapA, joinA, cusp, out var lastA) ||
                !MapCurve(last.Curve, mapB, joinB, cusp, out var lastB) ||
                !Ready(rib, lastA, lastB, cylinderA, cylinderB, out var terminal))
                return false;

            geometry = new(top.Id, top.First, top.Second, start, firstJoint, secondJoint, end, firstHeld, secondHeld,
                straight, conic, terminal, last, roundoff);
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }

        bool ReadJoint(BrepEdgeId first, BrepEdgeId second, out BrepVertexId vertex)
        {
            vertex = default;
            var a = body.GetEdge(first);
            var b = body.GetEdge(second);
            if (a.StartVertex is not { } left || a.EndVertex is not { } right || left == right ||
                b.StartVertex is not { } low || b.EndVertex is not { } high || low == high ||
                (left == low || left == high) == (right == low || right == high))
                return false;
            vertex = left == low || left == high ? left : right;
            return body.TryGetEdgeTurn(first, second, vertex, out var turn) && turn < Math.PI / 90;
        }

        bool ReadOtherEnd(BrepEdgeId id, BrepVertexId held, out BrepVertexId other)
        {
            var edge = body.GetEdge(id);
            var vertex = edge.StartVertex == held ? edge.EndVertex : edge.StartVertex;
            other = vertex.GetValueOrDefault();
            return vertex.HasValue && other != held;
        }

        bool ReadSharedBoundary(BrepFaceId first, BrepFaceId second, out BrepEdgeId held)
        {
            held = default;
            var common = body.GetFaceEdgeIds(first).Intersect(body.GetFaceEdgeIds(second)).ToArray();
            if (common is not [var id])
                return false;
            held = id;
            return true;
        }

        double FindHeldStation(BrepEdgeId held, Point3d point)
        {
            var edge = body.GetEdge(held);
            var options = new CurvePointSearchOptions(CurvePointQuery.Intersect, roundoff);
            var crossings = BrepCurveGeometry.SolvePoint(edge, point, options);
            if (crossings is not [var hit] || hit.Parameters.Length != 0 ||
                !(hit.Parameters.Min > edge.Interval.Min && hit.Parameters.Min < edge.Interval.Max) ||
                !ProvesHeldContact(held, hit.Parameters.Min, SplineKnotSide.Right, point) ||
                !ProvesHeldContact(held, hit.Parameters.Min, SplineKnotSide.Left, point))
                throw new ArithmeticException("The contact does not identify one station on the held side.");
            return hit.Parameters.Min;
        }

        bool ProvesHeldContact(BrepEdgeId id, double station, SplineKnotSide limit, Point3d point)
        {
            var edge = body.GetEdge(id);
            var uses = body.GetRadialEdgeUses(id);
            if (uses is not [var first, var second] || first.Face == second.Face ||
                !Same(edge.Curve.Evaluate(station, limit), point))
                return false;
            foreach (var use in uses)
            {
                var face = body.GetFace(use.Face);
                var trim = body.GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
                if (trim.Edge != id || trim.ParameterCurve is not { } parameters ||
                    !edge.Interval.HasSameBounds(parameters.DomainStart, parameters.DomainEnd))
                    return false;
                var uv = parameters.Evaluate(station, limit);
                var domain = face.ModeledDomain ?? face.Surface.ActiveSurfaceBounds;
                if (!uv.IsFinite || uv.Z != 0 || !domain.Contains(new Point2d(uv.X, uv.Y)) ||
                    !Same(face.Surface.Evaluate(uv.X, uv.Y), point))
                    return false;
            }
            return true;
        }

        bool Same(Point3d a, Point3d b) =>
            CurveGapQueries.TryBoundPointDistance(a, b, out var distance) && distance <= roundoff;
        bool OnAxis(Point3d point, Frame3d frame) => Radial(point, frame).Length <= roundoff;
        static Vector3d Radial(Point3d point, Frame3d frame)
        {
            var offset = point.OffsetFrom(frame.Origin);
            return offset.Subtract(frame.ZAxis.Scale(offset.Dot(frame.ZAxis)));
        }
        static Vector3d Normal(BrepChamferSupports support, BrepFaceId face) =>
            face == support.First ? support.FirstOutwardNormal : support.SecondOutwardNormal;
        static BSplineCurve Segment(Point3d a, Point3d b) => new(1, [a, b], [0, 0, 1, 1]);

        bool MapCurve(BSplineCurve source, Transform3d map, Point3d startPoint, Point3d endPoint,
            [NotNullWhen(true)] out BSplineCurve? curve)
        {
            curve = null;
            if (!source.TryTransformAffineCertified(map, out var mapped, out var gap) || gap > roundoff ||
                !mapped.IsClamped)
                return false;
            if (!Same(mapped.ControlPoints[0], startPoint))
                mapped = mapped.Reverse();
            var points = mapped.ControlPoints.ToArray();
            if (!Same(points[0], startPoint) || !Same(points[^1], endPoint))
                return false;
            // Only generated rail ends are unified, inside their arithmetic enclosure.
            points[0] = startPoint;
            points[^1] = endPoint;
            curve = new(mapped.Degree, points, mapped.Knots, mapped.Weights);
            return true;
        }

        bool Ready(BrepEdgeId guide, BSplineCurve first, BSplineCurve second, BrepFaceId firstOwner, BrepFaceId secondOwner,
            [NotNullWhen(true)] out TangentCuspChamferPiece? piece)
        {
            piece = null;
            if (!first.Knots.SequenceEqual(second.Knots) || !first.Weights.SequenceEqual(second.Weights) ||
                !Bind(firstOwner, first, out var a) || !Bind(secondOwner, second, out var b))
                return false;
            piece = new(guide, a, b);
            return true;
        }

        bool Bind(BrepFaceId owner, BSplineCurve rail, [NotNullWhen(true)] out TangentCuspChamferRail? lifted)
        {
            lifted = null;
            token.ThrowIfCancellationRequested();
            var face = body.GetFace(owner);
            var form = face.Surface;
            var domain = face.ModeledDomain ?? form.ActiveSurfaceBounds;
            var range = new ParameterInterval(rail.DomainStart, rail.DomainEnd);
            if (form.DropCurve(rail, SurfaceCurveDropBranchSelection.Closest, tolerance / 8, range, domain, keepDistant: false,
                    cancellationToken: token) is not [var drop] ||
                !CurveGapQueries.TryBoundLiftGapInDomain(rail, drop.Trace.ParameterCurve, form, domain, range, tolerance,
                    token, out var gap, usePolynomialPieces: true))
                return false;
            var parts = body.ClassifyFaceCurve(owner, drop.Trace, tolerance, token).Intervals;
            if (parts.IsEmpty || parts[0].Start.Parameter != range.Min || parts[^1].End.Parameter != range.Max)
                return false;
            foreach (var part in parts)
                if (part.Midpoint.Classification.Location != BrepFacePointLocation.Interior)
                    return false;
            lifted = new(owner, rail, drop.Trace.ParameterCurve, gap);
            return true;
        }
    }
}
