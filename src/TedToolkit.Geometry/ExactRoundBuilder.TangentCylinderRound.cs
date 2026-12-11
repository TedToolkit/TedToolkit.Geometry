// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the tangent end rib used by chamfer_chain_ending_at_single_branch_tangent_cusp_builds_both_hands.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal static bool TryInsertSelectedTangentCylinderRound(Brep body, BrepEdgeRound selection, double tolerance,
        CancellationToken cancellationToken, [NotNullWhen(true)] out Brep? rounded, out BrepFaceId roundFace)
    {
        rounded = null;
        roundFace = default;
        cancellationToken.ThrowIfCancellationRequested();
        if ((body.Faces.Length, body.Edges.Length, body.Vertices.Length, body.Loops.Length) != (8, 18, 12, 8) ||
            !(selection.Radius > tolerance) || !double.IsFinite(selection.Radius) ||
            body.GetEdge(selection.Edge) is not { StartVertex: { } start, EndVertex: { } end, CurveLabel: null, MassAttribute: null } ||
            start == end || body.GetVertex(start).MassAttribute is not null || body.GetVertex(end).MassAttribute is not null ||
            !body.GetVertex(end).Point.OffsetFrom(body.GetVertex(start).Point).TryNormalizeDirection(out var axis) ||
            !body.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid ||
            !TryInsertStraightBlendAtCurvedEnds(body, selection.Edge, start, end, axis, selection.Radius, chamfer: false,
                tolerance, out rounded, requireTangentCylinderEnd: true))
            return false;

        cancellationToken.ThrowIfCancellationRequested();
        roundFace = new(body.Faces.Length);
        return true;
    }

    private static bool TryFitTangentCylindricalRound(Brep body, BrepVertexId vertex, Vector3d along,
        CylinderSurface3d cylinder, BSplineSurface cap, BSplineSurface round, BrepEdgeUse first, BrepEdgeUse second,
        Bounds2d window, double tolerance, [NotNullWhen(true)] out SplineSurfaceIntersectionCurve? section)
    {
        section = null;
        var axis = cylinder.Frame.ZAxis;
        var origin = cylinder.Frame.Origin;
        var corner = body.GetVertex(vertex).Point;
        var scale = Math.Max(1, Math.Max(corner.MaximumMagnitude, Math.Max(origin.MaximumMagnitude, cylinder.Radius)));
        var roundoff = Math.BitIncrement(CertifiedGeometry.Gamma(256) * scale);
        if (!(roundoff <= tolerance / 16) || Math.Abs(axis.Dot(along)) > AngularRoundoff ||
            !axis.Cross(along).TryNormalizeDirection(out var radial) ||
            !TryReadOpenIsoTrim(cap, first.ParameterCurve, out var a, out var b) ||
            !TryReadOpenIsoTrim(cap, second.ParameterCurve, out var c, out var d))
            return false;
        var cornerOffset = corner.OffsetFrom(origin);
        if (cornerOffset.Dot(radial) < 0)
            radial = radial.Scale(-1);
        if (Math.Abs(cornerOffset.Dot(radial) - cylinder.Radius) > roundoff || Math.Abs(cornerOffset.Dot(along)) > roundoff)
            return false;

        if (body.GetEdge(first.Edge).EndVertex == vertex)
            (a, b) = (b, a);
        if (body.GetEdge(second.Edge).EndVertex == vertex)
            (c, d) = (d, c);
        if (a != c || !ProvesContact(OnCap(a), corner))
            return false;
        var firstIsRuling = IsRuling(a, b);
        if (firstIsRuling == IsRuling(c, d))
            return false;

        var (alongRuling, alongArc) = firstIsRuling ? (b, d) : (d, b);
        var angularU = a.Y == alongArc.Y;
        var angleStart = angularU ? a.X : a.Y;
        var angleEnd = angularU ? alongArc.X : alongArc.Y;
        var heightStart = angularU ? a.Y : a.X;
        var heightEnd = angularU ? alongRuling.Y : alongRuling.X;
        if (!ReadsCylinderRulings() || angleStart == angleEnd || heightStart == heightEnd)
            return false;

        var angles = new ParameterInterval(angleStart, angleEnd);
        var arc = angularU ? cap.CreateIsoCurveAtV(heightStart, angles) : cap.CreateIsoCurveAtU(heightStart, angles);
        var projected = Array.ConvertAll(arc.ControlPoints.ToArray(), point => point.Along(axis, -point.OffsetFrom(origin).Dot(axis)));
        var ring = new BSplineCurve(arc.Degree, projected, arc.Knots, arc.Weights);
        if (!ring.TryReadOffsetCircle(roundoff, out var circle, out var capSweep) ||
            !(capSweep > AngularRoundoff && capSweep <= Math.PI / 2 + AngularRoundoff) ||
            !ProvesContact(circle.Center, origin) || Math.Abs(circle.Radius - cylinder.Radius) > roundoff ||
            !ProvesContact(ring.Evaluate(angleStart), origin.Along(radial, cylinder.Radius)))
            return false;
        var branch = Math.Sign(ring.EvaluateWithDerivative(angleStart).Derivative.Dot(along) * (angleEnd - angleStart));
        if (branch == 0)
            return false;

        var roundDomain = round.ActiveSurfaceBounds;
        var profile = round.CreateIsoCurveAtU(0);
        if (profile is not { Degree: 2, ControlPoints.Length: 3 } ||
            !profile.TryReadOffsetCircle(roundoff, out var rolling, out var sweep) ||
            !(sweep > AngularRoundoff && sweep <= Math.PI / 2 + AngularRoundoff))
            return false;
        var atTangent = profile.Evaluate(firstIsRuling ? roundDomain.V.Min : roundDomain.V.Max);
        var tangentOffset = atTangent.OffsetFrom(origin);
        var contactDirection = atTangent.OffsetFrom(rolling.Center);
        var tangentStation = -tangentOffset.Dot(along);
        if (Math.Abs(tangentOffset.Dot(radial) - cylinder.Radius) > roundoff ||
            !roundDomain.U.Contains(tangentStation) ||
            contactDirection.Subtract(radial.Scale(rolling.Radius)).Length > roundoff)
            return false;
        var liftedTangent = round.Evaluate(tangentStation, firstIsRuling ? roundDomain.V.Min : roundDomain.V.Max);
        if (!ProvesContact(liftedTangent.Along(axis, -liftedTangent.OffsetFrom(origin).Dot(axis)),
                origin.Along(radial, cylinder.Radius)))
            return false;
        var opposite = profile.Evaluate(firstIsRuling ? roundDomain.V.Max : roundDomain.V.Min);
        var radialMinimum = opposite.OffsetFrom(origin).Dot(radial);
        if (!(radialMinimum > roundoff && cylinder.Radius - radialMinimum > roundoff))
            return false;

        section = SurfaceIntersections.FitMonotoneSplineSection(round, roundDomain, cap, window, corner,
            roundDomain.V, Read, tolerance / 16);
        return true;

        Point3d OnCap(Point3d uv) => cap.Evaluate(uv.X, uv.Y);

        bool ProvesContact(Point3d firstPoint, Point3d secondPoint) =>
            CurveGapQueries.TryBoundPointDistance(firstPoint, secondPoint, out var error) && error <= roundoff;

        bool IsRuling(Point3d start, Point3d stop)
        {
            var step = OnCap(stop).OffsetFrom(OnCap(start));
            return step.Cross(axis).Length <= roundoff && Math.Abs(step.Dot(axis)) > tolerance;
        }

        bool ReadsCylinderRulings()
        {
            var (angularDegree, axialDegree, angularCount, axialCount) = angularU
                ? (cap.DegreeU, cap.DegreeV, cap.ControlPointCountU, cap.ControlPointCountV)
                : (cap.DegreeV, cap.DegreeU, cap.ControlPointCountV, cap.ControlPointCountU);
            if (angularDegree != 2 || angularCount != 3 || axialDegree != 1 || axialCount != 2 ||
                round.ControlPointCountU != 2 || round.ControlPointCountV != 3 || cap.Weights.IsEmpty)
                return false;
            var sign = Math.Sign((OnCap(alongRuling).OffsetFrom(OnCap(a)).Dot(axis)) * (heightEnd - heightStart));
            if (sign == 0)
                return false;
            // The rational weights agree along every axial ruling. The original
            // height at each end of that ruling may vary with the angular station.
            for (var i = 0; i < angularCount; i++)
            {
                var low = angularU ? 2 * i : i;
                var high = angularU ? low + 1 : i + angularCount;
                var step = cap.ControlPoints[high].OffsetFrom(cap.ControlPoints[low]);
                if (!(cap.Weights[low] > 0) || cap.Weights[low] != cap.Weights[high] ||
                    step.Cross(axis).Length > roundoff || !(sign * step.Dot(axis) > tolerance))
                    return false;
            }
            return true;
        }

        (Point2d First, Point2d Second) Read(double station)
        {
            var point = profile.Evaluate(station);
            var delta = point.OffsetFrom(origin);
            var lateral = delta.Dot(radial);
            // At a shared tangent ruling the radial inset is the squared chord
            // divided by twice the rolling radius. This keeps the double root
            // stable even when the lateral projection rounds to the cap radius.
            var branchDistance = point.OffsetFrom(atTangent).Length *
                Math.Sqrt((cylinder.Radius + lateral) / (2 * rolling.Radius));
            var angle = Math.Atan2(branchDistance, lateral);
            if (!(lateral > 0 && angle <= capSweep + AngularRoundoff))
                throw new ArithmeticException("The tangent cylinder end rib leaves its angular window.");
            var angular = ReadAngularStation(angle);
            var axialStation = branch * branchDistance - delta.Dot(along);
            var roundUv = new Point2d(axialStation, station);
            if (!roundDomain.Contains(roundUv, OpenChartRoundoff(roundDomain.U)))
                throw new ArithmeticException("The tangent cylinder end rib leaves the rolling chart.");
            roundUv = roundDomain.Clamp(roundUv);
            var targetHeight = round.Evaluate(roundUv.X, roundUv.Y).OffsetFrom(origin).Dot(axis);
            var firstHeight = At(angular, heightStart).OffsetFrom(origin).Dot(axis);
            var lastHeight = At(angular, heightEnd).OffsetFrom(origin).Dot(axis);
            if (!(Math.Abs(lastHeight - firstHeight) > tolerance))
                throw new ArithmeticException("The tangent cylinder end rib has a collapsed axial ruling.");
            var height = double.Lerp(heightStart, heightEnd, (targetHeight - firstHeight) / (lastHeight - firstHeight));
            var capUv = ChartPoint(angular, height);
            if (!window.Contains(capUv, Math.Max(OpenChartRoundoff(window.U), OpenChartRoundoff(window.V))))
                throw new ArithmeticException("The tangent cylinder end rib leaves its original active charts.");
            return (roundUv, window.Clamp(capUv));
        }

        double ReadAngularStation(double target)
        {
            if (target == 0)
                return angleStart;
            var lo = 0d;
            var hi = 1d;
            for (var i = 0; i < 53; i++)
            {
                var middle = double.Lerp(lo, hi, .5);
                var delta = ring.Evaluate(double.Lerp(angleStart, angleEnd, middle)).OffsetFrom(origin);
                var angle = Math.Atan2(branch * delta.Dot(along), delta.Dot(radial));
                if (angle < target)
                    lo = middle;
                else
                    hi = middle;
            }
            return double.Lerp(angleStart, angleEnd, double.Lerp(lo, hi, .5));
        }

        Point2d ChartPoint(double angle, double height) => angularU ? new(angle, height) : new(height, angle);

        Point3d At(double angle, double height)
        {
            var p = ChartPoint(angle, height);
            return cap.Evaluate(p.X, p.Y);
        }
    }

    private static bool TryHoldTangentCylinderEndClocks(Brep body, OpenRoundEnd end, BrepVertexId oldVertex,
        double tolerance, [NotNullWhen(true)] out OpenRoundEnd? held)
    {
        held = null;
        if (!Hold(end.FirstEdge, end.Cut.ControlPoints[0], out var first) ||
            !Hold(end.SecondEdge, end.Cut.ControlPoints[^1], out var second))
            return false;
        held = end with { First = first, Second = second, UsesHeldEndClocks = true };
        return true;

        bool Hold(BrepEdgeId id, Point3d contact, out OpenRoundShortening cut)
        {
            cut = default;
            var edge = body.GetEdge(id);
            var fromStart = edge.StartVertex == oldVertex;
            if ((!fromStart && edge.EndVertex != oldVertex) ||
                !HasCertifiedTwoOwnerTrims(body, id, tolerance, requireSameClock: true, default) ||
                body.ClosestPointOnEdge(id, contact, 0) is not { EdgeParameter: { } at, Distance: var gap } ||
                !(gap <= tolerance / 16 && edge.Interval.Min < at && at < edge.Interval.Max))
                return false;
            var owner = body.GetLoop(end.Loop).Edges.ToArray().Single(use => use.Edge == id);
            var clock = fromStart ? new ParameterInterval(at, edge.Interval.Max) : new(edge.Interval.Min, at);
            cut = new(edge.Curve, new BoundedUvCurve(owner.ParameterCurve, clock), clock, PreserveRayTraversal: true);
            return true;
        }
    }

    private static bool TryCertifyTangentCylinderRound(Brep original, Brep candidate, BrepEdgeId guide,
        OpenRoundEnd near, OpenRoundEnd far, double tolerance, [NotNullWhen(true)] out Brep? closed)
    {
        closed = null;
        var radial = new BrepEdgeUseReference[]?[candidate.Edges.Length];
        for (var i = 0; i < original.Edges.Length; i++)
        {
            if (i == guide.Index || original.GetAuthoredRadialUses(i) is not { } authored)
                continue;
            var current = candidate.GetRadialEdgeUses(new(i)).ToArray();
            radial[i] = Array.ConvertAll(authored, use => current.Single(item => item.Face == use.Face &&
                item.LoopIndex == use.LoopIndex && item.IsUpper == use.IsUpper));
        }
        var result = new Brep(candidate.Vertices.ToArray(), candidate.Edges.ToArray(), candidate.Loops.ToArray(),
            candidate.Faces.ToArray(), candidate.Shells.ToArray(), candidate.Regions.ToArray(), radial,
            tolerance: candidate.Tolerance).ReanchorAuthoredRadialUses(default);

        foreach (var id in new[] { near.FirstEdge, near.SecondEdge, far.FirstEdge, far.SecondEdge, guide })
            if (!HasCertifiedTwoOwnerTrims(result, id, tolerance, requireSameClock: true, default))
                return false;
        for (var i = original.Edges.Length; i < result.Edges.Length; i++)
            if (!HasCertifiedTwoOwnerTrims(result, new(i), tolerance, requireSameClock: true, default))
                return false;
        var validation = result.CheckBrep(BrepValidationLevel.Full);
        if (!validation.IsValid)
        {
            var retired = original.GetEdge(guide);
            BrepVertexId[] contacts = [retired.StartVertex!.Value, retired.EndVertex!.Value,
                new(original.Vertices.Length), new(original.Vertices.Length + 1)];
            if (!validation.GeometryChecked || validation.ToleranceGaps is not { UnmeasuredGapCount: 0 } gaps ||
                validation.Findings.Any(finding => finding.Severity != BrepValidationSeverity.Warning &&
                    (finding.Kind != BrepValidationKind.ToleranceGap || finding.Entity != BrepTopologyEntity.Vertex ||
                        !contacts.Contains(new(finding.Index)))))
                return false;
            foreach (var issue in gaps.Issues)
                if (issue.Vertex is not { } vertex || !contacts.Contains(vertex))
                    return false;
            var scale = Math.Max(1, contacts.Max(id => result.GetVertex(id).Point.MaximumMagnitude));
            var roundoff = Math.Min(tolerance / 16, scale * CertifiedGeometry.Gamma(256));
            if (!TryCoverTaperedWedgeRoundoff(result, contacts, roundoff, out var covered))
                return false;
            foreach (var id in contacts)
                covered[id.Index] = covered[id.Index] with { Tolerance = Math.Max(covered[id.Index].Tolerance, result.GetVertex(id).Tolerance) };
            result = new Brep(covered, result.Edges.ToArray(), result.Loops.ToArray(), result.Faces.ToArray(),
                result.Shells.ToArray(), result.Regions.ToArray(), radial, tolerance: result.Tolerance).ReanchorAuthoredRadialUses(default);
            if (!result.CheckBrep(BrepValidationLevel.Full).IsValid)
                return false;
        }
        if (!result.CheckOutwardSolid().IsOutward)
            return false;
        closed = result;
        return true;
    }
}
