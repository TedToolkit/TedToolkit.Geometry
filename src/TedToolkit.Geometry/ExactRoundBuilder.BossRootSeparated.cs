// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the bounded separated section in SolidCore #20421. The profile follows
// solidcore-ops/tests/blend.rs::tangent_box_round_volume and the axial plane
// crease graph in blend/blend_corner/rollover/crease.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private sealed record SeparatedBossRootEnd(BrepFaceId Outer, BrepVertexId Bend,
        BrepEdgeId Ruling, BrepEdgeId FloorEdge, TorusPlaneIntersectionCurve Meridian, TorusPlaneIntersectionCurve OuterRib);

    private sealed record SeparatedBossRootPiece(BrepEdgeId Guide, OpenCapSite Site, TorusFaceLabel Label,
        SurfaceSplineForm Chart, BSplineCurve WallRail, ICurve3d WallTrim, BSplineCurve FloorRail, BSplineCurve Joint,
        TorusPlaneIntersectionCurve Terminal);

    private sealed record SeparatedBossRootPlan(BrepFaceId Wall, BrepFaceId Floor, BrepEdgeId OldSeam,
        BrepVertexId Start, BrepVertexId Joint, BrepVertexId End, SeparatedBossRootPiece Low,
        SeparatedBossRootPiece High, SeparatedBossRootEnd Split);

    internal static bool TryInsertSeparatedCircularBossRootPair(Brep body, BrepEdgeRound first, BrepEdgeRound last, double tolerance,
        [NotNullWhen(true)] out Brep? rounded, out BrepFaceId firstRound, out BrepFaceId lastRound, CancellationToken cancellationToken)
    {
        rounded = null;
        firstRound = lastRound = default;
        cancellationToken.ThrowIfCancellationRequested();
        if (first.Edge == last.Edge || first.Radius != last.Radius || !(first.Radius > tolerance) ||
            (body.Faces.Length, body.Edges.Length, body.Vertices.Length, body.Shells.Length) != (8, 19, 13, 2) ||
            !body.IsManifoldSolid || body.GetMaterialCensus() != (1, 0) ||
            !body.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
            return false;
        try
        {
            var lower = first;
            var upper = last;
            var reversed = body.GetEdge(lower.Edge).StartVertex == body.GetEdge(upper.Edge).EndVertex;
            if (reversed)
                (lower, upper) = (upper, lower);
            if (!TryPrepareSeparatedBossRootPair(body, lower, upper, tolerance, cancellationToken, out var plan) ||
                !TryAssembleSeparatedBossRootPair(body, plan, tolerance, cancellationToken, out rounded))
                return false;
            firstRound = new(body.Faces.Length + (reversed ? 1 : 0));
            lastRound = new(body.Faces.Length + (reversed ? 0 : 1));
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }

    private static bool TryPrepareSeparatedBossRootPair(Brep body, BrepEdgeRound lower, BrepEdgeRound upper, double tolerance,
        CancellationToken cancellationToken, [NotNullWhen(true)] out SeparatedBossRootPlan? plan)
    {
        plan = null;
        var lowGuide = body.GetEdge(lower.Edge);
        var highGuide = body.GetEdge(upper.Edge);
        if (lowGuide.StartVertex is not { } start || lowGuide.EndVertex is not { } joint ||
            highGuide.StartVertex != joint || highGuide.EndVertex is not { } end || start == joint || start == end || joint == end ||
            lowGuide.MassAttribute is not null || highGuide.MassAttribute is not null ||
            body.GetRadialEdgeUses(lower.Edge) is not [var a, var b] || a.Face == b.Face ||
            body.GetRadialEdgeUses(upper.Edge) is not [var c, var d] ||
            !((a.Face == c.Face && b.Face == d.Face) || (a.Face == d.Face && b.Face == c.Face)))
            return false;
        var (wall, floor) = body.GetFace(a.Face).SurfaceLabel is CylinderFaceLabel ? (a.Face, b.Face) : (b.Face, a.Face);
        var host = body.GetFace(wall);
        if (host.SurfaceLabel is not CylinderFaceLabel cylinder || host.Loops.Length != 1 ||
            !host.Surface.LiesOnAnalyticSupport(new CylinderSurface3d(cylinder.Frame, cylinder.Radius)) ||
            body.GetFace(floor).Plane is not { } floorPlane || !TryReadOpenCap(body, wall, floor, lower.Edge, start, out var lowSite) ||
            !TryReadOpenCap(body, wall, floor, upper.Edge, end, out var highSite) || lowSite.Id == highSite.Id ||
            !TryReadOpenCapPlane(body, lowSite.Id, out var firstPlane) || !TryReadOpenCapPlane(body, highSite.Id, out var lastPlane))
            return false;
        var ids = Enumerable.Range(0, body.Edges.Length).Select(i => new BrepEdgeId(i)).ToArray();
        var incident = ids.Where(id => id != lower.Edge && id != upper.Edge &&
            OtherSeparatedVertex(body.GetEdge(id), joint).HasValue).ToArray();
        if (incident is not [var seam] || body.GetRadialEdgeUses(seam) is not [var m, var n] ||
            m.Face != wall || n.Face != wall || m.IsUpper == n.IsUpper)
            return false;

        var radius = lower.Radius;
        if (!ReadTorus(lower.Edge, lowGuide, out var lowCircle, out var lowAngles, out var lowLabel) ||
            !ReadTorus(upper.Edge, highGuide, out var highCircle, out var highAngles, out var highLabel) ||
            !IsTangentEndPlane(lastPlane, body.GetVertex(end).Point, highCircle, tolerance) ||
            !TryPrepareSeparatedBossRootEnd(body, floor, wall, lowSite, start, lowCircle, lowLabel,
                SurfaceSplineForm.Create(lowLabel, lowAngles), firstPlane, floorPlane, ids, tolerance, cancellationToken,
                out var lowChart, out var split))
            return false;

        var highBounds = body.GetFace(highSite.Id).ModeledDomain!.Value;
        foreach (var point in SurfaceSplineForm.Create(highLabel, highAngles).Spline.ControlPoints)
            highBounds = highBounds.Include(lastPlane.GetParameters(point));
        var highFit = SurfaceIntersections.FitInnerTangentTorusEndWithChart(highLabel, highAngles, lastPlane, highBounds,
            atStart: false, tolerance / 4);
        if (highFit.Curves is not [var highRib] ||
            !ReadPiece(lower.Edge, lowGuide, lowSite, lowLabel, lowChart, split.OuterRib, atStart: true, out var one) ||
            !ReadPiece(upper.Edge, highGuide, highSite, highLabel, highFit.Torus, highRib, atStart: false, out var two) ||
            !TryReadSeparatedMaterialUse(body, floor, out var floorUse) ||
            !TryReadPlanarRoundFace(body, floorUse, tolerance, out var platform) ||
            !FitsOpenCircularPlanarRail(body, platform, lower.Edge, split.FloorEdge, highSite.Second, one.FloorRail, tolerance) ||
            !FitsOpenCircularPlanarRail(body, platform, upper.Edge, split.FloorEdge, highSite.Second, two.FloorRail, tolerance) ||
            !ClearsOpenRoundFaces(body, wall, floor, lowSite.Id, highSite.Id, one.Chart.Spline, tolerance, one.Label, [split.Outer]) ||
            !ClearsOpenRoundFaces(body, wall, floor, lowSite.Id, highSite.Id, two.Chart.Spline, tolerance, two.Label, [split.Outer]))
            return false;

        var clock = SeparatedCurveClock(one.Joint);
        if (clock != SeparatedCurveClock(two.Joint) || !one.Joint.TryBoundCorrespondenceGap(clock, two.Joint, clock,
                out var gap, cancellationToken: cancellationToken) || !(gap <= tolerance / 4) || !ClearsOtherWallEdges())
            return false;
        plan = new(wall, floor, seam, start, joint, end, one, two, split);
        return true;

        bool ReadTorus(BrepEdgeId guideId, BrepEdge guide, out Circle3d circle, out Bounds2d angles, out TorusFaceLabel label)
        {
            angles = default;
            label = default!;
            if (!TryReadOpenCircle(guide, tolerance / 8, out circle, out var sweep) ||
                Math.Abs(circle.Radius - cylinder.Radius) > tolerance / 8 ||
                circle.Frame.ZAxis.Cross(cylinder.Frame.ZAxis).Length * circle.Radius > tolerance / 8 ||
                !body.TryTraceRollingBallSpine(guideId, radius, out var spine, tolerance / 16) ||
                !spine.TryEvaluate(guide.Interval.Min, out var station) ||
                !Frame3d.TryCreateFromStep(circle.Center.Along(circle.Frame.ZAxis, radius), circle.Frame.ZAxis,
                    body.GetVertex(guide.StartVertex!.Value).Point.OffsetFrom(circle.Center), out var frame))
                return false;
            var major = cylinder.Radius + radius;
            if (!SeparatedNear(station.Center, frame.Origin.Along(frame.XAxis, major), tolerance / 4))
                return false;
            label = new(frame, major, radius, Math.PI);
            angles = new(0, 0, sweep, Math.PI / 2);
            return true;
        }

        bool ReadPiece(BrepEdgeId guideId, BrepEdge guide, OpenCapSite site, TorusFaceLabel label, SurfaceSplineForm chart,
            TorusPlaneIntersectionCurve terminal, bool atStart, [NotNullWhen(true)] out SeparatedBossRootPiece? piece)
        {
            piece = null;
            var domain = chart.ModeledDomain;
            var uJoint = atStart ? domain.U.Max : domain.U.Min;
            var uFloor = terminal.TorusParameters.ControlPoints[^1].X;
            if (uFloor == uJoint || !domain.U.Contains(uFloor))
                return false;
            var wallRail = chart.Spline.CreateIsoCurveAtV(domain.V.Min, domain.U);
            var floorRail = chart.Spline.CreateIsoCurveAtV(domain.V.Max, new(uJoint, uFloor));
            var cut = chart.Spline.CreateIsoCurveAtU(uJoint, domain.V);
            if (!TryReadSeparatedTrim(body, wall, guideId, out var original) ||
                !TryMakeRoundRailTrim(host, new(wallRail, domain.U, guide.StartVertex, guide.EndVertex), original, tolerance, out var wallTrim) ||
                !SeparatedNear(terminal.Curve.ControlPoints[^1], floorRail.Evaluate(uFloor), tolerance / 8))
                return false;
            piece = new(guideId, site, label, chart, wallRail, wallTrim, floorRail, cut, terminal);
            return true;
        }

        bool ClearsOtherWallEdges()
        {
            var frame = one.Label.Frame;
            var axis = new RoundedVector3d(frame.ZAxis);
            var center = new RoundedVector3d(frame.Origin);
            foreach (var id in body.GetFaceEdgeIds(wall))
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (id == lower.Edge || id == upper.Edge || id == lowSite.First || id == highSite.First || id == seam)
                    continue;
                if (BrepCurveGeometry.ReadExactAffineSpline(body.GetEdge(id).Curve, body.GetEdge(id).Interval) is not { } form)
                    return false;
                var below = true;
                var above = true;
                foreach (var point in form.ControlPoints)
                {
                    var height = (new RoundedVector3d(point) - center).Dot(axis);
                    below &= height.High < -radius - tolerance;
                    above &= height.Low > tolerance;
                }
                if (!below && !above)
                    return false;
            }
            return true;
        }
    }

    private static bool TryPrepareSeparatedBossRootEnd(Brep body, BrepFaceId floor, BrepFaceId wall, OpenCapSite site,
        BrepVertexId lowVertex, Circle3d circle, TorusFaceLabel torus, SurfaceSplineForm form, PlanarSurface3d meridianPlane,
        PlanarSurface3d floorPlane, BrepEdgeId[] ids, double tolerance, CancellationToken cancellationToken,
        out SurfaceSplineForm chart, [NotNullWhen(true)] out SeparatedBossRootEnd? split)
    {
        chart = form;
        split = null;
        if (OtherSeparatedVertex(body.GetEdge(site.Second), lowVertex) is not { } bend ||
            body.GetEdge(site.Second).MassAttribute is not null || body.GetVertex(bend).MassAttribute is not null)
            return false;
        var axis = torus.Frame.ZAxis;
        var radial = torus.Frame.XAxis;
        var tangent = torus.Frame.YAxis;
        var low = body.GetVertex(lowVertex).Point;
        var w = body.GetVertex(bend).Point;
        var wRay = w.OffsetFrom(circle.Center);
        var rho0 = wRay.Dot(radial);
        var minor = torus.MinorRadius;
        var major = torus.MajorRadius;
        var delta = rho0 - circle.Radius;
        var numerical = tolerance / 64;
        if (!(delta > body.Tolerance && delta < minor - tolerance && double.IsFinite(delta)) ||
            Math.Abs(wRay.Dot(tangent)) > numerical || Math.Abs(wRay.Dot(axis)) > numerical ||
            Math.Abs(meridianPlane.Normal.Dot(axis)) > AngularRoundoff ||
            Math.Abs(meridianPlane.Normal.Dot(radial)) > AngularRoundoff ||
            Math.Abs(floorPlane.Normal.Dot(axis)) < 1 - AngularRoundoff ||
            Math.Abs(w.GetSignedProjection(meridianPlane.Origin, meridianPlane.Normal)) > numerical ||
            Math.Abs(w.GetSignedProjection(floorPlane.Origin, floorPlane.Normal)) > numerical ||
            Math.Abs(low.GetSignedProjection(meridianPlane.Origin, meridianPlane.Normal)) > numerical ||
            !IsSeparatedAffine(body.GetEdge(site.Second)))
            return false;

        var rulings = ids.Where(IsOuterRuling).ToArray();
        if (rulings is not [var outerRuling] || OtherSeparatedFace(body, outerRuling, site.Id) is not { } outerFace ||
            !TryReadOpenCapPlane(body, outerFace, out var outerPlane))
            return false;
        var floors = ids.Where(id => OtherSeparatedVertex(body.GetEdge(id), bend).HasValue &&
            OtherSeparatedFace(body, id, outerFace) == floor).ToArray();
        if (floors is not [var outerFloor] || !IsSeparatedAffine(body.GetEdge(outerFloor)) ||
            body.GetEdge(outerRuling).MassAttribute is not null || body.GetEdge(outerFloor).MassAttribute is not null)
            return false;

        var domain = form.ModeledDomain;
        var sUv = form.ToSplineParameters(new(0, 2 * Math.Asin(Math.Sqrt(delta / (2 * minor)))));
        var (meridian, uv2d) = form.CreateIsoTrimAtU(domain.U.Min, new(domain.V.Min, sUv.Y));
        var p = meridian.ControlPoints[0];
        var s = meridian.ControlPoints[^1];
        var sExpected = w.Along(axis, minor - Math.Sqrt(delta * (2 * minor - delta)));
        if (!SeparatedNear(p, low.Along(axis, minor), numerical) || !SeparatedNear(s, sExpected, numerical))
            return false;
        var meridianClock = SeparatedCurveClock(meridian);
        var meridianUv = BossRootLineUv(new(domain.U.Min, domain.V.Min, 0), new(domain.U.Min, sUv.Y, 0), meridianClock);
        var meridianTrim = ProjectPlane(body.GetFace(site.Id), new(meridian, meridianClock, null, null));
        if (!CurveGapQueries.TryBoundLiftGapInDomain(meridian, uv2d, form.Spline, domain, meridianClock, tolerance / 4,
                cancellationToken, out var meridianTorus, usePolynomialPieces: true) ||
            !TryProveSeparatedPlaneLift(body.GetFace(site.Id), meridian, meridianTrim, tolerance / 4, out var meridianSide))
            return false;

        var run = Math.Sqrt((major - rho0) * (major + rho0));
        var floorAngle = Math.Atan2(run, rho0);
        if (!(run > tolerance && floorAngle < form.AnalyticChart.Domain.U.Max))
            return false;
        var qUv = form.ToSplineParameters(new(floorAngle, Math.PI / 2));
        var q = form.Spline.Evaluate(qUv.X, qUv.Y);
        if (!SeparatedNear(q, w.Along(tangent, run), numerical) ||
            !ReadSeparatedFloorClock(body, outerFloor, bend, q, tolerance, out _))
            return false;
        var outerDomain = body.GetFace(outerFace).ModeledDomain!.Value;
        foreach (var point in new[] { w, s, q, s.Along(tangent, run) })
            outerDomain = outerDomain.Include(outerPlane.GetParameters(point));
        var fitted = SurfaceIntersections.FitMonotoneSplineSection(form.Spline, domain, outerPlane.CreatePatch(outerDomain), outerDomain,
            s, new(0, run), ReadOuter, tolerance / 8);
        var controls = fitted.Curve.ControlPoints.ToArray();
        if (!CurveGapQueries.TryBoundPointDistance(controls[0], s, out var a) ||
            !CurveGapQueries.TryBoundPointDistance(controls[^1], q, out var b) || !(Math.Max(a, b) <= numerical))
            return false;
        foreach (var weight in fitted.Curve.Weights)
            if (!(weight > 0 && double.IsFinite(weight)))
                return false;
        controls[0] = s;
        controls[^1] = q;
        var outerRib = new BSplineCurve(fitted.Curve.Degree, controls, fitted.Curve.Knots, fitted.Curve.Weights);
        var debit = Math.Max(a, b);
        var outerTorus = ((RoundedInterval)fitted.FirstLiftDeviationBound).TightAdd(debit).High;
        var outerSide = ((RoundedInterval)fitted.SecondLiftDeviationBound).TightAdd(debit).High;
        if (!(outerTorus <= tolerance / 4 && outerSide <= tolerance / 4))
            return false;
        split = new(outerFace, bend, outerRuling, outerFloor,
            new(meridian, (BSplineCurve)meridianUv, meridianTrim, meridianSide, IsTangent: false) { TorusLiftDeviationBound = meridianTorus },
            new(outerRib, fitted.FirstParameters, fitted.SecondParameters, outerSide, IsTangent: false) { TorusLiftDeviationBound = outerTorus });
        return true;

        (Point2d, Point2d) ReadOuter(double x)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (x == 0)
                return (sUv, outerPlane.GetParameters(s));
            if (x == run)
                return (qUv, outerPlane.GetParameters(q));
            var rho = double.Hypot(rho0, x);
            var difference = delta + x * x / (rho + rho0);
            var sag = Math.Sqrt(difference * (2 * minor - difference));
            var inward = minor - difference;
            var rise = inward * inward / (minor + sag);
            return (form.ToSplineParameters(new(Math.Atan2(x, rho0), 2 * Math.Asin(Math.Sqrt(difference / (2 * minor))))),
                outerPlane.GetParameters(w.Along(tangent, x).Along(axis, rise)));
        }

        bool IsOuterRuling(BrepEdgeId id)
        {
            var edge = body.GetEdge(id);
            if (id == site.Second || OtherSeparatedVertex(edge, bend) is not { } far ||
                OtherSeparatedFace(body, id, site.Id) is not { } other || other == wall || other == floor ||
                !TryReadOpenCapPlane(body, other, out var plane) || !IsSeparatedAffine(edge))
                return false;
            var direction = body.GetVertex(far).Point.OffsetFrom(w);
            return direction.Dot(axis) < 0 && direction.Cross(axis).Length <= numerical &&
                Math.Abs(plane.Normal.Dot(radial)) >= 1 - AngularRoundoff &&
                Math.Abs(plane.Normal.Dot(axis)) <= AngularRoundoff &&
                Math.Abs(w.GetSignedProjection(plane.Origin, plane.Normal)) <= numerical;
        }
    }

    private static bool TryReadOpenCapPlane(Brep body, BrepFaceId id, [NotNullWhen(true)] out PlanarSurface3d? plane)
    {
        var face = body.GetFace(id);
        plane = face.Plane;
        return plane is not null && face is { Loops.Length: 1, ModeledDomain: not null, SurfaceLabel: null,
            ProceduralBlend: null, ProceduralSweep: null, DraftedSurface: null, MassAttribute: null };
    }

    private static bool TryReadSeparatedMaterialUse(Brep body, BrepFaceId id, out BrepFaceUse use)
    {
        foreach (var shell in body.Shells)
            if (!body.GetRegion(shell.Region).IsVoid)
                foreach (var item in shell.Faces)
                    if (item.Face == id)
                    {
                        use = item;
                        return true;
                    }
        use = default;
        return false;
    }

    private static bool TryReadSeparatedTrim(Brep body, BrepFaceId face, BrepEdgeId edge, [NotNullWhen(true)] out ICurve3d? trim)
    {
        trim = null;
        if (body.GetRadialEdgeUses(edge) is not [var a, var b] || (a.Face == face) == (b.Face == face))
            return false;
        var use = a.Face == face ? a : b;
        trim = body.GetLoop(body.GetFace(face).Loops[use.LoopIndex]).GetTrim(use.TrimIndex).ParameterCurve;
        return trim is not null;
    }

    private static bool IsSeparatedAffine(BrepEdge edge) =>
        BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval) is { Degree: 1, ControlPoints.Length: 2 } line &&
        (line.Weights.IsEmpty || (line.Weights is [var a, var b] && a == b && a > 0));

    private static BrepVertexId? OtherSeparatedVertex(BrepEdge edge, BrepVertexId id) =>
        edge.StartVertex == id ? edge.EndVertex : edge.EndVertex == id ? edge.StartVertex : null;

    private static BrepFaceId? OtherSeparatedFace(Brep body, BrepEdgeId id, BrepFaceId face) =>
        body.GetRadialEdgeUses(id) is [var a, var b] && (a.Face == face) != (b.Face == face) ? a.Face == face ? b.Face : a.Face : null;

    private static ParameterInterval SeparatedCurveClock(ICurve3d curve) => new(curve.DomainStart, curve.DomainEnd);

    private static bool SeparatedNear(Point3d a, Point3d b, double tolerance) =>
        CurveGapQueries.TryBoundPointDistance(a, b, out var gap) && gap <= tolerance;
}
