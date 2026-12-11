// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Prepares the original cone and radial cap charts in
// round_end_past_side_edge.rs::a_concave_round_whose_face_runs_on_past_the_end_face_builds.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal sealed record RevolvedWedgeRoundSide(BrepEdgeId Id, BSplineCurve Spatial, BSplineCurve OnCone, BSplineCurve OnCap);

    internal sealed record RevolvedWedgeRoundEnd(BrepVertexId Corner, BrepFaceId Cap, BrepLoopId Loop,
        RevolvedWedgeRoundSide Ring, RevolvedWedgeRoundSide Wedge, BSplineSurface CapSurface,
        BSplineCurve Rib, BSplineCurve OnRound, BSplineCurve OnCap, double OldChartGap, double RibLiftGap);

    internal sealed record RevolvedWedgeRoundRail(BrepFaceId Face, BrepLoopId Loop, ICurve3d SourceTrim,
        BSplineCurve Curve, BSplineCurve Trim, double LiftGap);

    internal sealed record RevolvedWedgeRoundPlan(CircularRoundPatch Patch, RevolvedWedgeRoundRail Ring,
        RevolvedWedgeRoundRail Wedge, RevolvedWedgeRoundEnd First, RevolvedWedgeRoundEnd Last);

    internal static bool TryPrepareRevolvedWedgeRound(Brep body, BrepEdgeId guide, double radius, double tolerance,
        CancellationToken token, [NotNullWhen(true)] out RevolvedWedgeRoundPlan? plan)
    {
        plan = null;
        token.ThrowIfCancellationRequested();
        if (!(tolerance > 0 && double.IsFinite(tolerance) && radius > tolerance && double.IsFinite(radius)) ||
            (body.Faces.Length, body.Edges.Length, body.Vertices.Length, body.Loops.Length) != (11, 23, 14, 13) ||
            !body.IsManifoldSolid || body.GetMaterialCensus() != (1, 0) || (uint)guide.Index >= (uint)body.Edges.Length)
            return false;

        try
        {
            var edge = body.GetEdge(guide);
            if (edge is not { Curve: BSplineCurve { Degree: 2, ControlPoints.Length: 3 }, MassAttribute: null,
                    StartVertex: { } start, EndVertex: { } end } ||
                body.GetVertex(start).MassAttribute is not null || body.GetVertex(end).MassAttribute is not null ||
                !TryReadOpenCircle(edge, tolerance / 16, out var circle, out var sweep) || !(sweep < Math.PI / 2) ||
                body.GetEdgeConvexityAtVertex(guide, start, AngularRoundoff) is not false ||
                body.GetEdgeConvexityAtVertex(guide, end, AngularRoundoff) is not false ||
                body.GetRadialEdgeUses(guide) is not [var ringUse, var wedgeUse] || ringUse.Face == wedgeUse.Face)
                return false;

            if (!body.GetFace(ringUse.Face).Surface.IsPeriodic(SurfaceParameterAxis.U))
                (ringUse, wedgeUse) = (wedgeUse, ringUse);
            var ringFace = body.GetFace(ringUse.Face);
            var wedgeFace = body.GetFace(wedgeUse.Face);
            if (!ringFace.Surface.IsPeriodic(SurfaceParameterAxis.U) || wedgeFace.Surface.IsPeriodic(SurfaceParameterAxis.U) ||
                ringFace.Surface.RecognizeAnalyticSupport(tolerance) is not ConeSurface3d ring ||
                wedgeFace.Surface.RecognizeAnalyticSupport(tolerance) is not ConeSurface3d wedge ||
                !TryReadOpenCap(body, ringUse.Face, wedgeUse.Face, guide, start, out var firstCap) ||
                !TryReadOpenCap(body, ringUse.Face, wedgeUse.Face, guide, end, out var lastCap) ||
                firstCap.Id == lastCap.Id || firstCap.First == lastCap.First || firstCap.Second == lastCap.Second ||
                !HasCertifiedTwoOwnerTrims(body, guide, tolerance, requireSameClock: true, token))
                return false;

            var direction = ring.Frame.ZAxis.Dot(circle.Frame.ZAxis);
            if (!(Math.Abs(direction) > 1 - CertifiedGeometry.Gamma(64)) ||
                !TryCreateCircularRound(new(ring, -radius), new(wedge, -radius), body.GetVertex(start).Point,
                    Math.CopySign(sweep, direction), out var patch, tolerance) ||
                !ReadRevolvedWedgeRoundEnd(body, ringUse.Face, wedgeUse.Face, firstCap, start, patch, first: true,
                    tolerance, token, out var first) ||
                !ReadRevolvedWedgeRoundEnd(body, ringUse.Face, wedgeUse.Face, lastCap, end, patch, first: false,
                    tolerance, token, out var last) ||
                !ReadRevolvedWedgeRoundRail(body, ringUse, edge, patch.Surface.CreateIsoCurveAtV(0), first.Ring, last.Ring,
                    tolerance, token, out var ringRail) ||
                !ReadRevolvedWedgeRoundRail(body, wedgeUse, edge, patch.Surface.CreateIsoCurveAtV(1), first.Wedge, last.Wedge,
                    tolerance, token, out var wedgeRail) ||
                !CertifyRevolvedWedgeForeignBoundaries(body, patch, ringUse.Face, wedgeUse.Face, firstCap.Id,
                    lastCap.Id, tolerance, token) ||
                !ClearsOpenRoundFaces(body, ringUse.Face, wedgeUse.Face, firstCap.Id, lastCap.Id, patch.Surface,
                    tolerance, patch.SurfaceLabel) ||
                !body.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
                !body.CheckOutwardSolid(cancellationToken: token).IsOutward)
                return false;
            plan = new(patch, ringRail, wedgeRail, first, last);
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }

    private static bool CertifyRevolvedWedgeForeignBoundaries(Brep body, CircularRoundPatch patch, BrepFaceId first, BrepFaceId second,
        BrepFaceId firstCap, BrepFaceId lastCap, double tolerance, CancellationToken token)
    {
        if (!OpenBlendProjection.TryCreate(patch.Surface, out _))
            return true;
        var hull = patch.Surface.GetControlNetBounds();
        for (var index = 0; index < body.Faces.Length; index++)
        {
            token.ThrowIfCancellationRequested();
            var id = new BrepFaceId(index);
            if (id == first || id == second || id == firstCap || id == lastCap)
                continue;
            var face = body.GetFace(id);
            var clearance = tolerance + (face.ProceduralBlend?.FormDeviationBound ?? 0);
            if (hull.MinimumDistanceTo(face.Surface.GetControlNetBounds()) > clearance ||
                OpenTorusClearsCylinder(patch.SurfaceLabel, face, clearance) ||
                !TryReadPlanarRoundFace(body, new(id, false), tolerance, out var planar) ||
                !planar.Uses.All(use => body.GetEdge(use.Edge).Curve is Line3d or LineSegment3d or BSplineCurve))
                continue;

            // The ordinary clearance query can project this face's spatial edge boundary.
            // Certify that the actual authored boundary cannot depart from that projection.
            for (var slot = 0; slot < planar.Uses.Length; slot++)
            {
                var occurrence = planar.Uses[slot];
                var expected = new BrepEdgeUseReference(id, 0, slot, occurrence.IsReversed);
                if (!body.GetRadialEdgeUses(occurrence.Edge).Contains(expected) ||
                    !HasCertifiedTwoOwnerTrims(body, occurrence.Edge, tolerance, requireSameClock: false, token))
                    return false;
            }
        }
        return true;
    }

    private static bool ReadRevolvedWedgeRoundEnd(Brep body, BrepFaceId ring, BrepFaceId wedge, OpenCapSite site,
        BrepVertexId corner, CircularRoundPatch patch, bool first, double tolerance, CancellationToken token,
        [NotNullWhen(true)] out RevolvedWedgeRoundEnd? end)
    {
        end = null;
        var face = body.GetFace(site.Id);
        if (face is not { MassAttribute: null, SurfaceLabel: null, ProceduralBlend: null, ProceduralSweep: null,
                DraftedSurface: null, OffsetDefinition: null, ScrewSweepDefinition: null, NativeScrewProvenance: null } ||
            !body.TryReadRadialFaceSides(site.Id, ring, out var material, out _, requireMaterial: true) ||
            !TryReadPlanarRoundFace(body, material, tolerance, out var cap))
            return false;

        var u = first ? 0d : 1d;
        var rib = patch.Surface.CreateIsoCurveAtU(u);
        var position = body.GetVertex(corner).Point;
        var a = rib.ControlPoints[0];
        var b = rib.ControlPoints[^1];
        var axis = patch.Centerline.Circle.Frame.ZAxis;
        var reach = Math.Min(tolerance / 8, Math.BitIncrement(CertifiedGeometry.Gamma(1024) *
            Math.Max(1, position.MaximumMagnitude)));
        if (!(reach > 0) || Math.Abs(cap.Chart.Frame.ZAxis.Dot(axis)) * position.MaximumMagnitude > reach ||
            !FitsPlanarEndCut(body, cap, position, a, b, rib, tolerance, BrepFacePointLocation.Outside) ||
            !ClearsHeldCapBoundary() ||
            !ReadRevolvedWedgeRoundSide(body, site.First, corner, ring, site.Id, a, extends: true, tolerance, reach,
                token, out var ringSide) ||
            !ReadRevolvedWedgeRoundSide(body, site.Second, corner, wedge, site.Id, b, extends: false, tolerance, reach,
                token, out var wedgeSide))
            return false;

        var ribOnCap = new BSplineCurve(rib.Degree, Array.ConvertAll(rib.ControlPoints.ToArray(), Project), rib.Knots, rib.Weights);
        var curveClock = new ParameterInterval(rib.DomainStart, rib.DomainEnd);
        var onRound = new LineSegment3d(new(u, 0, 0), new(u, 1, 0)).ToBSplineCurve(curveClock);
        var bounds = face.Surface.ActiveSurfaceBounds;
        foreach (var trim in new[] { ribOnCap, ringSide.OnCap, wedgeSide.OnCap })
            foreach (var uv in trim.ControlPoints)
                bounds = bounds.Include(new Point2d(uv.X, uv.Y));
        var form = face.Surface.ContinueEndpointSpanTo(bounds.Min.X, SurfaceParameterAxis.U)
            .ContinueEndpointSpanTo(bounds.Max.X, SurfaceParameterAxis.U)
            .ContinueEndpointSpanTo(bounds.Min.Y, SurfaceParameterAxis.V)
            .ContinueEndpointSpanTo(bounds.Max.Y, SurfaceParameterAxis.V);
        var authored = face.Surface.ActiveSurfaceBounds;
        var cover = form.CoverCoincidentSurface(face.Surface, reach, allowWrappedSeams: false, cancellationToken: token);
        if (cover is not { Status: CoincidentSurfaceCoverStatus.Covered, OtherMap: { } map, MaximumGap: { } oldGap } ||
            !ReferenceEquals(cover.Surface, form) || map != new SurfaceCoverMap(authored, authored) ||
            !ReadLift(rib, ribOnCap, form, tolerance, token, out var ribGap) ||
            !ReadLift(rib, onRound, patch.Surface, tolerance, token, out _) ||
            !ReadLift(ringSide.Spatial, ringSide.OnCap, form, tolerance, token, out _) ||
            !ReadLift(wedgeSide.Spatial, wedgeSide.OnCap, form, tolerance, token, out _))
            return false;
        end = new(corner, site.Id, site.Loop, ringSide, wedgeSide, form, rib, onRound, ribOnCap, oldGap, ribGap);
        return true;

        Point3d Project(Point3d point)
        {
            var uv = cap.Chart.ParametersOf(point);
            return new(uv.X, uv.Y, 0);
        }

        bool ClearsHeldCapBoundary()
        {
            var ribSpan = AxialSpan(rib);
            var original = body.GetLoop(site.Loop);
            for (var slot = 0; slot < original.TrimCount; slot++)
            {
                token.ThrowIfCancellationRequested();
                var trim = original.GetTrim(slot);
                if (trim.Edge is not { } id)
                    return false;
                if (id == site.First || id == site.Second)
                    continue;
                if (body.GetRadialEdgeUses(id) is not [var one, var two] ||
                    !(IsOriginalCapUse(one) || IsOriginalCapUse(two)) ||
                    !HasCertifiedTwoOwnerTrims(body, id, tolerance, requireSameClock: true, token))
                    return false;
                var edge = body.GetEdge(id);
                if (BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval) is not { } curve)
                    return false;
                var held = AxialSpan(curve);
                if (!(held.Max + 2 * reach + tolerance < ribSpan.Min || ribSpan.Max + 2 * reach + tolerance < held.Min))
                    return false;

                bool IsOriginalCapUse(BrepEdgeUseReference use) =>
                    use.Face == site.Id && use.LoopIndex == 0 && use.TrimIndex == slot && use.IsUpper == trim.IsReversed;
            }
            return true;
        }

        ParameterInterval AxialSpan(BSplineCurve curve)
        {
            var span = ParameterInterval.Empty;
            foreach (var control in curve.ControlPoints)
                span = span.Include(control.GetSignedProjection(position, axis));
            return span;
        }
    }

    private static bool ReadRevolvedWedgeRoundSide(Brep body, BrepEdgeId id, BrepVertexId corner, BrepFaceId cone, BrepFaceId cap,
        Point3d target, bool extends, double tolerance, double reach, CancellationToken token,
        [NotNullWhen(true)] out RevolvedWedgeRoundSide? side)
    {
        side = null;
        var edge = body.GetEdge(id);
        if (edge is not { StartVertex: { } start, EndVertex: { } end, MassAttribute: null } || start != corner && end != corner ||
            !HasCertifiedTwoOwnerTrims(body, id, tolerance, requireSameClock: true, token) ||
            ReadAffine(body, id, cone, edge.Interval) is not { } onCone ||
            ReadAffine(body, id, cap, edge.Interval) is not { } onCap ||
            ReadLine(edge.Curve, edge.Interval) is not { } spatial)
            return false;
        var original = edge.Interval;
        var from = spatial.ControlPoints[0];
        var to = spatial.ControlPoints[^1];
        var chord = to.OffsetFrom(from);
        if (!chord.TryGetLengthAndDirection(out var length, out var direction) || !(length > tolerance))
            return false;
        var distance = target.OffsetFrom(from).Dot(direction);
        var parameter = original.Evaluate(distance / length);
        if (!CurveGapQueries.TryBoundPointDistance(target, from.Along(direction, distance), out var roundoff) || roundoff > reach ||
            (extends ? start == corner ? !(parameter < original.Min) : !(parameter > original.Max) :
                !(original.Min < parameter && parameter < original.Max)))
            return false;
        var kept = start == corner ? new ParameterInterval(parameter, original.Max) : new ParameterInterval(original.Min, parameter);
        var edited = Change(spatial);
        var coneTrim = Change(onCone);
        var capTrim = Change(onCap);
        if (!ReadLift(edited, coneTrim, body.GetFace(cone).Surface, tolerance, token, out _) ||
            extends && (!SameClock(spatial, edited) || !SameClock(onCone, coneTrim) || !SameClock(onCap, capTrim)))
            return false;
        side = new(id, edited, coneTrim, capTrim);
        return true;

        BSplineCurve Change(BSplineCurve source) => extends ? source.ExtendToParameter(parameter) : source.Extract(kept);

        bool SameClock(BSplineCurve first, BSplineCurve second) =>
            first.TryBoundCorrespondenceGap(original, second, original, out var error, cancellationToken: token) && error <= reach;
    }

    private static bool ReadRevolvedWedgeRoundRail(Brep body, BrepEdgeUseReference use, BrepEdge edge, BSplineCurve rail,
        RevolvedWedgeRoundSide first, RevolvedWedgeRoundSide last, double tolerance, CancellationToken token,
        [NotNullWhen(true)] out RevolvedWedgeRoundRail? result)
    {
        result = null;
        var face = body.GetFace(use.Face);
        var loop = face.Loops[use.LoopIndex];
        var original = body.GetLoop(loop).GetTrim(use.TrimIndex).ParameterCurve;
        if (ReadRetimedLine(original, edge.Interval) is not { } map ||
            map.ControlPoints[0].Y != map.ControlPoints[^1].Y || !(map.ControlPoints[0].X < map.ControlPoints[^1].X))
            return false;
        var plane = face.Surface;
        var near = ReadContact(first, rail.ControlPoints[0]);
        var far = ReadContact(last, rail.ControlPoints[^1]);
        if (near is not { } a || far is not { } b ||
            Math.Abs(a.Y - b.Y) > OpenChartRoundoff(plane.ActiveSurfaceBounds.V) || a.Y == map.ControlPoints[0].Y ||
            a.X != map.ControlPoints[0].X || b.X != map.ControlPoints[^1].X)
            return false;
        var railClock = new ParameterInterval(rail.DomainStart, rail.DomainEnd);
        if (railClock != edge.Interval)
            return false;
        var uv = new BSplineCurve(map.Degree, Array.ConvertAll(map.ControlPoints.ToArray(), p => p with { Y = a.Y }),
            map.Knots, map.Weights);
        if (!RailRunsInsideOwner() || !ReadLift(rail, uv, plane, tolerance, token, out var gap))
            return false;
        result = new(use.Face, loop, original, rail, uv, gap);
        return true;

        Point3d? ReadContact(RevolvedWedgeRoundSide side, Point3d point)
        {
            var t0 = side.Spatial.DomainStart;
            var t1 = side.Spatial.DomainEnd;
            var nearStart = side.Spatial.Evaluate(t0).OffsetFrom(point).Length <= tolerance / 8;
            var nearEnd = side.Spatial.Evaluate(t1).OffsetFrom(point).Length <= tolerance / 8;
            return nearStart == nearEnd ? null : side.OnCone.Evaluate(nearStart ? t0 : t1);
        }

        bool RailRunsInsideOwner()
        {
            var bounds = plane.ActiveSurfaceBounds;
            var uSlack = OpenChartRoundoff(bounds.U);
            var vSlack = OpenChartRoundoff(bounds.V);
            var boundary = body.GetLoop(loop);
            for (var slot = 0; slot < boundary.TrimCount; slot++)
            {
                token.ThrowIfCancellationRequested();
                if (slot == use.TrimIndex)
                    continue;
                var trim = boundary.GetTrim(slot);
                if (trim.Edge is not { } id || trim.ParameterCurve is null)
                    return false;
                if (id == first.Id || id == last.Id)
                {
                    var side = id == first.Id ? first.OnCone : last.OnCone;
                    var endU = id == first.Id ? a.X : b.X;
                    if (side.ControlPoints[0].X != endU || side.ControlPoints[^1].X != endU)
                        return false;
                    continue;
                }
                var clock = body.GetEdge(id).Interval;
                if (BrepCurveGeometry.ReadExactAffineSpline(trim.ParameterCurve, clock) is not { } other)
                    return false;
                var hull = Bounds2d.Empty;
                foreach (var control in other.ControlPoints)
                    hull = hull.Include(new Point2d(control.X, control.Y));
                if (!(hull.Max.X + uSlack < a.X || b.X + uSlack < hull.Min.X ||
                      hull.Max.Y + vSlack < a.Y || a.Y + vSlack < hull.Min.Y))
                    return false;
            }
            var midpoint = uv.Evaluate(railClock.Midpoint);
            return body.ClassifyFaceUv(use.Face, new(midpoint.X, midpoint.Y), tolerance).Location == BrepFacePointLocation.Interior;
        }
    }

    private static BSplineCurve? ReadAffine(Brep body, BrepEdgeId id, BrepFaceId face, ParameterInterval range)
    {
        foreach (var use in body.GetRadialEdgeUses(id))
            if (use.Face == face)
            {
                var loop = body.GetFace(face).Loops[use.LoopIndex];
                return ReadLine(body.GetLoop(loop).GetTrim(use.TrimIndex).ParameterCurve, range);
            }
        return null;
    }

    private static BSplineCurve? ReadLine(ICurve3d source, ParameterInterval range) =>
        ReadRetimedLine(source, range) is { } line &&
        (line.Weights.IsEmpty || line.Weights is [var weight, var equal] && weight == equal) ? line : null;

    private static BSplineCurve? ReadRetimedLine(ICurve3d source, ParameterInterval range) =>
        BrepCurveGeometry.ReadExactAffineSpline(source, range) is { Degree: 1, ControlPoints.Length: 2 } line &&
        line.DomainStart == range.Min && line.DomainEnd == range.Max ? line : null;

    private static bool ReadLift(BSplineCurve spatial, BSplineCurve uv, BSplineSurface surface, double tolerance,
        CancellationToken token, out double gap) =>
        CurveGapQueries.TryBoundLiftGapInDomain(spatial, uv, surface, surface.ActiveSurfaceBounds,
            new(spatial.DomainStart, spatial.DomainEnd), tolerance, token, out gap);
}
