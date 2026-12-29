// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the neutral chord round in solidcore-ops/src/offset/tests.rs::a_drafted_cylinder_flat_keeps_the_top_edge_for_a_later_fillet.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private static bool TryReadDraftedCylinderChord(Brep body, BrepFaceId first, BrepFaceId second, BrepFaceId left,
        BrepFaceId right, BrepVertexId start, BrepVertexId end, double tolerance, out BrepFaceId neutral)
    {
        neutral = default;
        if (body.Faces.Length is < 4 or > 5 ||
            body.GetFace(left).SurfaceLabel is not CylinderFaceLabel a ||
            body.GetFace(right).SurfaceLabel is not CylinderFaceLabel b ||
            Math.Abs(a.Radius - b.Radius) > tolerance ||
            a.Frame.ZAxis.Cross(b.Frame.ZAxis).Length * a.Radius > tolerance ||
            b.Frame.Origin.OffsetFrom(a.Frame.Origin).Cross(a.Frame.ZAxis).Length > tolerance)
            return false;

        var definition = body.GetFace(first).DraftedSurface;
        neutral = second;
        if (definition is null)
        {
            definition = body.GetFace(second).DraftedSurface;
            neutral = first;
        }
        var cap = body.GetFace(neutral);
        if (definition is not { OriginalSupport: PlanarSurface3d, Support: PlanarSurface3d } ||
            cap.DraftedSurface is not null || !AffineSurfaceChart.TryCreate(cap.Surface, out var chart))
            return false;
        var plane = definition.Draft.NeutralPlane;
        return plane.Normal.Cross(a.Frame.ZAxis).Length * a.Radius <= tolerance &&
            plane.Normal.Cross(chart.Frame.ZAxis).Length * a.Radius <= tolerance &&
            Math.Abs(chart.Frame.Origin.OffsetFrom(plane.Origin).Dot(plane.Normal)) <= tolerance &&
            Math.Abs(body.GetVertex(start).Point.OffsetFrom(plane.Origin).Dot(plane.Normal)) <= tolerance &&
            Math.Abs(body.GetVertex(end).Point.OffsetFrom(plane.Origin).Dot(plane.Normal)) <= tolerance;
    }

    private static bool TryFitDraftedCylinderChordEnd(Brep body, OpenCapSite cap, BrepVertexId corner,
        BrepFaceId neutral, Vector3d along, BSplineSurface round, double tolerance,
        [NotNullWhen(true)] out OpenRoundEnd? result)
    {
        result = null;
        var face = body.GetFace(cap.Id);
        if (face.SurfaceLabel is not CylinderFaceLabel label)
            return false;
        var support = new CylinderSurface3d(label.Frame, label.Radius);
        var surface = face.Surface;
        if (!surface.LiesOnAnalyticSupport(support))
            return false;
        var boundary = body.GetLoop(cap.Loop).Edges.ToArray();
        var first = boundary.Single(use => use.Edge == cap.First);
        var second = boundary.Single(use => use.Edge == cap.Second);
        var firstIsNeutral = MeetsNeutral(first);
        if (firstIsNeutral == MeetsNeutral(second))
            return false;
        var rim = firstIsNeutral ? first : second;
        if (!TryReadDraftChordCylinderWindow(body, corner, surface, support, rim, along, tolerance, out var local,
                out var near, out var far, out var inward) ||
            !TryFitRegularTransverseCylinderChartEnd(body.GetVertex(corner).Point, along, support, local, round,
                near, far, near, inward, tolerance, out var section, referenceAtChartStart: true))
            return false;

        var (curve, onRound, onCap) = (section.Curve, section.FirstParameters, section.SecondParameters);
        if (onRound.ControlPoints[0].Y > onRound.ControlPoints[^1].Y)
            (curve, onRound, onCap) = (curve.Reverse(), onRound.Reverse(), onCap.Reverse());
        var v = round.ActiveSurfaceBounds.V;
        var slack = OpenChartRoundoff(v);
        if (Math.Abs(onRound.ControlPoints[0].Y - v.Min) > slack ||
            Math.Abs(onRound.ControlPoints[^1].Y - v.Max) > slack)
            return false;
        var previous = onRound.ControlPoints[0].Y;
        foreach (var point in onRound.ControlPoints[1..])
        {
            if (point.Y < previous - slack)
                return false;
            previous = point.Y;
        }

        if (!ReadContact(first, curve.ControlPoints[0], out var a, out var uvA) ||
            !ReadContact(second, curve.ControlPoints[^1], out var b, out var uvB))
            return false;
        onCap = WithOpenTrimEnds(onCap, uvA, uvB);
        onRound = WithOpenTrimEnds(onRound, onRound.ControlPoints[0] with { Y = v.Min },
            onRound.ControlPoints[^1] with { Y = v.Max });

        var region = new FaceUvRegion(body, face, trimRecoveryTolerance: tolerance);
        var retained = region.ClipParameterIntervals(onCap, CancellationToken.None);
        var middle = onCap.Evaluate(onCap.DomainStart + (onCap.DomainEnd - onCap.DomainStart) * .5);
        if (retained.Count != 1 || body.ClassifyFaceUv(cap.Id, new(middle.X, middle.Y), tolerance).Location != BrepFacePointLocation.Interior ||
            !OnContact(first.Edge, onCap.DomainStart, retained[0].Min) ||
            !OnContact(second.Edge, onCap.DomainEnd, retained[0].Max) ||
            !CheckCylindricalEndLift(round, onRound, curve, tolerance) ||
            !CheckCylindricalEndLift(surface, onCap, curve, tolerance))
            return false;

        result = new(cap.Id, cap.Loop, cap.First, cap.Second, curve, onRound, onCap, a, b, UsesHeldEndClocks: true);
        return true;

        bool MeetsNeutral(BrepEdgeUse use)
        {
            var radial = body.GetRadialEdgeUses(use.Edge);
            return radial.Length == 2 && (radial[0].Face == neutral || radial[1].Face == neutral);
        }

        bool ReadContact(BrepEdgeUse use, Point3d point, out OpenRoundShortening cut, out Point3d uv)
        {
            if (use.Edge == rim.Edge)
                return TryShortenDraftChordRim(body, surface, use, corner, point, tolerance, out cut, out uv);

            uv = default;
            if (!TryShortenSplineEndEdge(body, surface, use, corner, point, tolerance, out cut, out _))
                return false;
            var edge = body.GetEdge(use.Edge);
            var held = new ParameterInterval(cut.Edge.DomainStart, cut.Edge.DomainEnd);
            var fromStart = edge.StartVertex == corner;
            var clock = fromStart ? held.Min : held.Max;
            uv = use.ParameterCurve.Evaluate(clock, fromStart ? SplineKnotSide.Right : SplineKnotSide.Left);
            if (!CurveGapQueries.TryBoundPointDistance(surface.Evaluate(uv.X, uv.Y), point, out var gap) || gap > tolerance / 8)
                return false;
            cut = cut with { Edge = edge.Curve, HeldClock = held, PreserveRayTraversal = true };
            return true;
        }

        bool OnContact(BrepEdgeId id, double end, double inside)
        {
            var edge = body.GetEdge(id);
            return end == inside ||
                CurveProximity.TryProveWithinDistance(curve, new(end, inside), edge.Curve, edge.Interval, tolerance / 2);
        }
    }

    private static bool TryShortenDraftChordRim(Brep body, BSplineSurface surface, BrepEdgeUse use, BrepVertexId corner,
        Point3d contact, double tolerance, out OpenRoundShortening cut, out Point3d uv)
    {
        cut = default;
        uv = default;
        var edge = body.GetEdge(use.Edge);
        var interval = edge.Interval;
        if (!IsOpen(edge) || !Touches(edge, corner) ||
            !interval.HasSameBounds(use.ParameterCurve.DomainStart, use.ParameterCurve.DomainEnd) ||
            BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, interval) is not { } spatial ||
            BrepCurveGeometry.ReadExactAffineSpline(use.ParameterCurve, interval) is not { } authored ||
            !interval.HasSameBounds(authored.DomainStart, authored.DomainEnd))
            return false;

        var drop = spatial.DropPoint(contact, new(CurvePointQuery.Intersect, tolerance / 2), interval).Solution;
        if (drop is not { IsRange: false } hit || hit.Distance > tolerance / 2 ||
            !(interval.Min < hit.Parameters.Min && hit.Parameters.Min < interval.Max))
            return false;

        var clock = hit.Parameters.Min;
        var fromStart = edge.StartVertex == corner;
        var held = fromStart ? new ParameterInterval(clock, interval.Max) : new(interval.Min, clock);
        var trace = new CurveOnSurface(surface, authored);
        // An affine, isoparametric pcurve lifts to an exact spline on the same held clock,
        // including when the carrier traverses the periodic chart in decreasing order.
        if (!trace.TryExtractExactIsoparametricCurve(held, out var lifted) ||
            !CurveGapQueries.TryProveSplineCorrespondence(spatial, lifted, held, tolerance, default, out _))
            return false;

        uv = use.ParameterCurve.Evaluate(clock, fromStart ? SplineKnotSide.Right : SplineKnotSide.Left);
        if (!CurveGapQueries.TryBoundPointDistance(surface.Evaluate(uv.X, uv.Y), contact, out var gap) || gap > tolerance / 8)
            return false;
        cut = new(edge.Curve, new BoundedUvCurve(use.ParameterCurve, held), held, PreserveRayTraversal: true);
        return true;
    }

    private static bool TryReadDraftChordCylinderWindow(Brep body, BrepVertexId corner, BSplineSurface surface,
        CylinderSurface3d support, BrepEdgeUse rim, Vector3d along, double tolerance,
        [NotNullWhen(true)] out BSplineSurface? local, out Point3d near, out Point3d far, out Point3d inward)
    {
        local = null;
        near = far = inward = default;
        var trim = rim.ParameterCurve is BoundedUvCurve bounded
            ? BrepCurveGeometry.ReadExactAffineSpline(bounded, bounded.Interval) : rim.ParameterCurve;
        if (trim is null || !TryReadOpenIsoTrim(surface, trim, out near, out far))
            return false;
        if (body.GetEdge(rim.Edge).EndVertex == corner)
            (near, far) = (far, near);

        var angularU = near.Y == far.Y;
        if (!HasAffineDraftChordAxis(surface, support.Frame.ZAxis, angularU, tolerance))
            return false;
        var domain = surface.ActiveSurfaceBounds;
        var height = angularU ? near.Y : near.X;
        var axial = angularU ? domain.V : domain.U;
        var farHeight = Math.Abs(axial.Max - height) > Math.Abs(axial.Min - height) ? axial.Max : axial.Min;
        var cornerAngle = angularU ? near.X : near.Y;
        var rimEnd = angularU ? far.X : far.Y;
        var angular = angularU ? domain.U : domain.V;
        var rimDirection = Math.Sign(rimEnd - cornerAngle);
        var opposite = rimDirection > 0 ? angular.Min : angular.Max;
        var span = Math.Min(Math.Abs(rimEnd - cornerAngle), Math.Abs(opposite - cornerAngle));
        var sign = Math.Sign(body.GetVertex(corner).Point.OffsetFrom(support.Frame.Origin).Dot(along));
        if (sign == 0 || height == farHeight || !(span > 0))
            return false;

        // The cap and the drafted wall contacts can sit on opposite sides of the
        // old corner clock. Keep both sides, while certifying the same transverse root.
        for (var i = 0; i < 16; i++)
        {
            var startAngle = angular.Clamp(cornerAngle - rimDirection * span);
            var farAngle = angular.Clamp(cornerAngle + rimDirection * span);
            if (startAngle == cornerAngle || farAngle == cornerAngle)
                return false;
            near = angularU ? new(startAngle, height, 0) : new(height, startAngle, 0);
            far = angularU ? new(farAngle, height, 0) : new(height, farAngle, 0);
            inward = angularU ? new(startAngle, farHeight, 0) : new(farHeight, startAngle, 0);
            var u = new ParameterInterval(near.X, angularU ? far.X : inward.X);
            var v = new ParameterInterval(near.Y, angularU ? inward.Y : far.Y);
            var candidate = surface.Extract(new(u, v));
            if (HasSingleBranch(candidate, support.Frame.Origin, along, sign, tolerance))
            {
                local = candidate;
                return true;
            }
            span *= .5;
        }
        return false;
    }

    private static bool HasAffineDraftChordAxis(BSplineSurface surface, Vector3d axis, bool angularU, double tolerance)
    {
        if (angularU ? surface.DegreeV != 1 || surface.ControlPointCountV != 2 :
            surface.DegreeU != 1 || surface.ControlPointCountU != 2)
            return false;
        var angularCount = angularU ? surface.ControlPointCountU : surface.ControlPointCountV;
        var angularStride = angularU ? surface.ControlPointCountV : 1;
        var axialStride = angularU ? 1 : surface.ControlPointCountV;
        var controls = surface.ControlPoints;
        var weights = surface.Weights;
        var delta = controls[axialStride].OffsetFrom(controls[0]);
        var travel = delta.Dot(axis);
        if (!(Math.Abs(travel) > tolerance) || delta.Cross(axis).Length > tolerance / 16)
            return false;
        for (var i = 0; i < angularCount; i++)
        {
            var a = i * angularStride;
            var b = a + axialStride;
            if ((!weights.IsEmpty && (!(weights[a] > 0) || weights[a] != weights[b])) ||
                controls[b].OffsetFrom(controls[a]).Subtract(delta).Length > tolerance / 16)
                return false;
        }
        return true;
    }

    private static bool HasSingleBranch(BSplineSurface patch, Point3d origin, Vector3d along, int sign, double tolerance)
    {
        var reference = new RoundedVector3d(origin);
        var direction = new RoundedVector3d(along);
        foreach (var control in patch.ControlPoints)
        {
            var reach = (new RoundedVector3d(control) - reference).Dot(direction);
            if (!((sign > 0 ? reach.Low : -reach.High) > 32 * tolerance))
                return false;
        }
        return true;
    }
}
