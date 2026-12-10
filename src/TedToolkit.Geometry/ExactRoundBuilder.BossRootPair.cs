// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the two circular sections and retained seam in SolidCore's blend/fillet_exact.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private sealed record BossRootPiece(BrepEdgeId Guide, OpenCapSite End, TorusFaceLabel Label, SurfaceSplineForm Chart,
        TorusPlaneIntersectionCurve Cut, BSplineCurve WallRail, ICurve3d WallTrim, BSplineCurve FloorRail, BSplineCurve Joint,
        double JointU, double FloorU, BossRootStandoffCap? Standoff, bool CompletedTangentLead);

    internal static bool TryInsertCircularBossRootPair(Brep body, BrepEdgeRound first, BrepEdgeRound last, double tolerance,
        [NotNullWhen(true)] out Brep? rounded, out BrepFaceId firstRound, out BrepFaceId lastRound, CancellationToken cancellationToken)
    {
        rounded = null;
        firstRound = lastRound = default;
        cancellationToken.ThrowIfCancellationRequested();
        if (first.Edge == last.Edge || first.Radius != last.Radius || !(first.Radius > tolerance) ||
            (body.Faces.Length, body.Edges.Length, body.Vertices.Length, body.Shells.Length) != (7, 15, 10, 2) ||
            !body.IsManifoldSolid || body.GetMaterialCensus() != (1, 0) ||
            !body.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
            return false;
        var shadow = body.GetEdge(first.Edge);
        var mate = body.GetEdge(last.Edge);
        var reversed = shadow.StartVertex == mate.EndVertex;
        if (reversed)
        {
            (first, last) = (last, first);
            (shadow, mate) = (mate, shadow);
        }
        if (shadow.StartVertex is not { } start || shadow.EndVertex is not { } joint || mate.StartVertex != joint ||
            mate.EndVertex is not { } end || start == end || start == joint || end == joint ||
            shadow.MassAttribute is not null || mate.MassAttribute is not null ||
            body.GetVertex(start).MassAttribute is not null || body.GetVertex(joint).MassAttribute is not null ||
            body.GetVertex(end).MassAttribute is not null ||
            body.GetRadialEdgeUses(first.Edge) is not [var a, var b] || a.Face == b.Face ||
            body.GetRadialEdgeUses(last.Edge) is not [var c, var d] ||
            !((a.Face == c.Face && b.Face == d.Face) || (a.Face == d.Face && b.Face == c.Face)))
            return false;
        var wall = a.Face;
        var floor = b.Face;
        if (body.GetFace(wall).SurfaceLabel is not CylinderFaceLabel)
            (wall, floor) = (floor, wall);
        var host = body.GetFace(wall);
        if (host.SurfaceLabel is not CylinderFaceLabel cylinder || host.Loops.Length != 1 ||
            !host.Surface.LiesOnAnalyticSupport(new CylinderSurface3d(cylinder.Frame, cylinder.Radius)) ||
            !ReadMaterialPlane(floor, out var platform) ||
            !TryReadOpenCap(body, wall, floor, first.Edge, start, out var startSite) ||
            !TryReadOpenCap(body, wall, floor, last.Edge, end, out var endSite) || startSite.Id == endSite.Id ||
            !ReadFirstEndPlane(startSite, start, cylinder, out var firstPlane, out var firstStandoff) ||
            !ReadMaterialPlane(endSite.Id, out var lastPlane))
            return false;
        var remaining = Enumerable.Range(0, body.Edges.Length).Select(i => new BrepEdgeId(i)).Where(id =>
        {
            var edge = body.GetEdge(id);
            return id != first.Edge && id != last.Edge && (edge.StartVertex == joint || edge.EndVertex == joint);
        }).ToArray();
        if (remaining is not [var seam] || body.GetRadialEdgeUses(seam) is not [var left, var right] ||
            left.Face != wall || right.Face != wall || left.IsUpper == right.IsUpper)
            return false;

        try
        {
            var radius = first.Radius;
            if (!PrepareFirst(out var one) ||
                !Prepare(last.Edge, mate, end, endSite, lastPlane, null, atStart: false, radius, host, cylinder, out var two))
                return false;
            var clock = new ParameterInterval(one.Joint.DomainStart, one.Joint.DomainEnd);
            if (clock != new ParameterInterval(two.Joint.DomainStart, two.Joint.DomainEnd) ||
                !one.Joint.TryBoundCorrespondenceGap(clock, two.Joint, clock, out var jointGap, cancellationToken: cancellationToken) ||
                !(jointGap <= tolerance / 4) ||
                !FitsOpenCircularPlanarRail(body, platform, first.Edge, startSite.Second, endSite.Second, one.FloorRail, tolerance) ||
                !FitsOpenCircularPlanarRail(body, platform, last.Edge, startSite.Second, endSite.Second, two.FloorRail, tolerance) ||
                !ClearsBossRootWall(body, wall, seam, one, two, tolerance) ||
                !ClearsOpenRoundFaces(body, wall, floor, startSite.Id, endSite.Id, one.Chart.Spline, tolerance, one.Label) ||
                !ClearsOpenRoundFaces(body, wall, floor, startSite.Id, endSite.Id, two.Chart.Spline, tolerance, two.Label) ||
                !TryAssembleBossRootPair(body, wall, floor, seam, start, joint, end, one, two, tolerance, cancellationToken, out rounded))
                return false;
            firstRound = new(body.Faces.Length + (reversed ? 1 : 0));
            lastRound = new(body.Faces.Length + (reversed ? 0 : 1));
            return true;

            bool PrepareFirst([NotNullWhen(true)] out BossRootPiece? piece)
            {
                if (Prepare(first.Edge, shadow, start, startSite, firstPlane, firstStandoff, atStart: true,
                        radius, host, cylinder, out piece))
                    return true;
                // A nearly coincident planar cap can pass the ordinary face admission
                // while its uncompensated tangent section still fails certification.
                return firstStandoff is null && ReadFirstStandoff(startSite, start, cylinder, out var retry) &&
                    Prepare(first.Edge, shadow, start, startSite, retry.Face, retry, atStart: true, radius, host, cylinder, out piece);
            }
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return false;
        }

        bool ReadMaterialPlane(BrepFaceId id, [NotNullWhen(true)] out PlanarTaperFace? plane)
        {
            plane = null;
            if (body.GetFace(id) is not { Plane: not null, SurfaceLabel: null, ProceduralBlend: null, ProceduralSweep: null, DraftedSurface: null })
                return false;
            return TryReadMaterialUse(id, out var side) && TryReadPlanarRoundFace(body, side, tolerance, out plane);
        }

        bool TryReadMaterialUse(BrepFaceId id, out BrepFaceUse use)
        {
            use = default;
            foreach (var shell in body.Shells)
                if (!body.GetRegion(shell.Region).IsVoid)
                    foreach (var side in shell.Faces)
                        if (side.Face == id)
                        {
                            use = side;
                            return true;
                        }
            return false;
        }

        bool ReadFirstEndPlane(OpenCapSite site, BrepVertexId outer, CylinderFaceLabel support,
            [NotNullWhen(true)] out PlanarTaperFace? plane, out BossRootStandoffCap? standoff)
        {
            standoff = null;
            if (ReadMaterialPlane(site.Id, out plane))
                return true;
            if (!ReadFirstStandoff(site, outer, support, out standoff))
                return false;
            plane = standoff.Face;
            return true;
        }

        bool ReadFirstStandoff(OpenCapSite site, BrepVertexId outer, CylinderFaceLabel support,
            [NotNullWhen(true)] out BossRootStandoffCap? standoff)
        {
            standoff = null;
            return TryReadMaterialUse(site.Id, out var side) &&
                TryReadBossRootStandoffCap(body, side, wall, support, site, outer, tolerance, cancellationToken, out standoff);
        }

        bool Prepare(BrepEdgeId id, BrepEdge edge, BrepVertexId outer, OpenCapSite endSite, PlanarTaperFace endPlane,
            BossRootStandoffCap? standoff, bool atStart, double radius, BrepFace host, CylinderFaceLabel cylinder,
            [NotNullWhen(true)] out BossRootPiece? piece)
        {
            piece = null;
            if (!TryReadOpenCircle(edge, tolerance / 8, out var circle, out var sweep) ||
                Math.Abs(circle.Radius - cylinder.Radius) > tolerance / 8 ||
                circle.Frame.ZAxis.Cross(cylinder.Frame.ZAxis).Length * circle.Radius > tolerance / 8 ||
                !body.TryTraceRollingBallSpine(id, radius, out var spine, tolerance / 16) ||
                !spine.TryEvaluate(edge.Interval.Min, out var station))
                return false;
            var axis = circle.Frame.ZAxis;
            var guideStart = body.GetVertex(edge.StartVertex!.Value).Point;
            var offset = station.Center.OffsetFrom(circle.Center).Dot(axis);
            var plane = standoff?.Plane ?? body.GetFace(endSite.Id).Plane!;
            var outside = body.GetVertex(outer).Point;
            if (Math.Abs(offset - radius) > tolerance / 4 ||
                !Frame3d.TryCreateFromStep(circle.Center.Along(axis, radius), axis, guideStart.OffsetFrom(circle.Center), out var frame))
                return false;
            var label = new TorusFaceLabel(frame, cylinder.Radius + radius, radius, Math.PI);
            var completeTangentLead = station.Center.OffsetFrom(frame.Origin.Along(frame.XAxis, label.MajorRadius)).Length > tolerance / 4;
            if (completeTangentLead)
            {
                if (!atStart || standoff is not null || !IsTangentEndPlane(plane, outside, circle, tolerance) ||
                    !TryCompleteTangentLead(frame, label.MajorRadius, out var completeSweep))
                    return false;
                sweep = completeSweep;
            }
            var angular = new Bounds2d(0, 0, sweep, Math.PI / 2);
            var bounds = body.GetFace(endSite.Id).ModeledDomain!.Value;
            foreach (var control in SurfaceSplineForm.Create(label, angular).Spline.ControlPoints)
                bounds = bounds.Include(plane.GetParameters(control));
            SurfaceSplineForm chart;
            TorusPlaneIntersectionCurve cut;
            if (standoff is not null)
            {
                if (!atStart || SurfaceIntersections.FitInnerStandoffTorusEnd(label, angular, plane, bounds,
                        tolerance / 4, standoff.Generator.Allowance, standoff.PlaneFormDebit, cancellationToken) is not { } compensated)
                    return false;
                chart = compensated.Torus;
                cut = compensated.Rib;
            }
            else
            {
                var fit = SurfaceIntersections.FitInnerAxialTorusEnd(label, angular, plane, bounds, atStart, tolerance / 4);
                if (fit is null && IsTangentEndPlane(plane, outside, circle, tolerance))
                    fit = SurfaceIntersections.FitInnerTangentTorusEndWithChart(label, angular, plane, bounds, atStart, tolerance / 4);
                if (fit is null || fit.Curves is not [var regularCut])
                    return false;
                chart = fit.Torus;
                cut = regularCut;
            }
            var capTop = cut.Curve.ControlPoints[0];
            var capFloor = cut.Curve.ControlPoints[^1];
            if (!FitsCapCut() ||
                !FitsEndLine(endSite.First, endSite.FirstEnd, capTop, extends: true) ||
                !FitsEndLine(endSite.Second, endSite.SecondEnd, capFloor, extends: false))
                return false;
            var domain = chart.ModeledDomain;
            var uJoint = atStart ? domain.U.Max : domain.U.Min;
            var uFloor = cut.TorusParameters.ControlPoints[^1].X;
            var railRange = new ParameterInterval(uJoint, uFloor);
            if (!(railRange.Length > 0))
                return false;
            var v = domain.V;
            var wallRail = chart.Spline.CreateIsoCurveAtV(v.Min, domain.U);
            var floorRail = chart.Spline.CreateIsoCurveAtV(v.Max, railRange);
            var jointCut = chart.Spline.CreateIsoCurveAtU(uJoint, v);
            var wallUse = body.GetRadialEdgeUses(id).ToArray().Single(use => use.Face == wall);
            var oldTrim = body.GetLoop(host.Loops[wallUse.LoopIndex]).GetTrim(wallUse.TrimIndex).ParameterCurve;
            if (!TryMakeRoundRailTrim(host, new(wallRail, domain.U, null, null), oldTrim, tolerance, out var wallTrim) ||
                cut.Curve.ControlPoints[0].OffsetFrom(wallRail.Evaluate(atStart ? domain.U.Min : domain.U.Max)).Length > tolerance / 2 ||
                cut.Curve.ControlPoints[^1].OffsetFrom(floorRail.Evaluate(uFloor)).Length > tolerance / 2)
                return false;
            piece = new(id, endSite, label, chart, cut, wallRail, wallTrim, floorRail, jointCut, uJoint, uFloor,
                standoff, completeTangentLead);
            return true;

            bool TryCompleteTangentLead(Frame3d tangentFrame, double majorRadius, out double correctedSweep)
            {
                correctedSweep = 0;
                var originalStart = edge.Curve.Evaluate(edge.Interval.Min);
                var originalEnd = edge.Curve.Evaluate(edge.Interval.Max);
                var corner = body.GetVertex(outer);
                var generator = body.GetEdge(endSite.First);
                var zone = Math.Min(body.Tolerance, edge.Tolerance > 0 ? edge.Tolerance : body.Tolerance);
                if (corner.Tolerance > 0)
                    zone = Math.Min(zone, corner.Tolerance / 2);
                if (!(originalStart.OffsetFrom(corner.Point).Length <= zone) ||
                    originalEnd.OffsetFrom(body.GetVertex(edge.EndVertex!.Value).Point).Length > tolerance / 8 ||
                    !body.TryBoundEdgeTrimGap(id, zone, out _, cancellationToken) ||
                    !Frame3d.TryCreateFromStep(tangentFrame.Origin, axis, originalStart.OffsetFrom(circle.Center), out var originalFrame) ||
                    station.Center.OffsetFrom(originalFrame.Origin.Along(originalFrame.XAxis, majorRadius)).Length > tolerance / 4 ||
                    generator.StartVertex is not { } lineStart || generator.EndVertex is not { } lineEnd ||
                    (lineStart != outer && lineEnd != outer) ||
                    !FollowsBoxSegment(generator, body.GetVertex(lineStart).Point, body.GetVertex(lineEnd).Point, tolerance) ||
                    !endSite.FirstEnd.OffsetFrom(corner.Point).TryNormalizeDirection(out var generatorDirection) ||
                    generatorDirection.Cross(axis).Length > AngularRoundoff)
                    return false;

                // The source station belongs to the authored arc. Add only the short arc from
                // the held tangent generator to that station. The opposite joint stays fixed.
                var angle = Math.Atan2(axis.Dot(tangentFrame.XAxis.Cross(originalFrame.XAxis)),
                    tangentFrame.XAxis.Dot(originalFrame.XAxis));
                correctedSweep = sweep + angle;
                return angle > 0 && angle * majorRadius <= zone && correctedSweep < Math.Tau;
            }

            bool FitsCapCut()
            {
                if (standoff is null)
                    return FitsPlanarEndCut(body, endPlane, outside, capTop, capFloor, cut.Curve, tolerance, BrepFacePointLocation.Outside);

                // The verified plane lift gives the cap's actual boundary. Use it for planar
                // containment while preserving the spatial rib on the held cylinder generator.
                var parameters = cut.PlaneParameters;
                var points = Array.ConvertAll(parameters.ControlPoints.ToArray(), uv => plane.Evaluate(uv.X, uv.Y));
                var projected = new BSplineCurve(parameters.Degree, points, parameters.Knots, parameters.Weights);
                var corner = plane.GetParameters(outside);
                return FitsPlanarEndCut(body, endPlane, plane.Evaluate(corner.X, corner.Y), points[0], points[^1],
                    projected, tolerance, BrepFacePointLocation.Outside);
            }

            bool FitsEndLine(BrepEdgeId basis, Point3d far, Point3d contact, bool extends)
            {
                if (extends && standoff is not null)
                    return standoff.Generator.FitsExtension(basis, contact, tolerance);
                var line = body.GetEdge(basis);
                if (line.StartVertex is not { } a || line.EndVertex is not { } b)
                    return false;
                var first = body.GetVertex(a).Point;
                var last = body.GetVertex(b).Point;
                var corner = outside;
                if (standoff is not null)
                {
                    // The standoff admission proved the original cap chart and the
                    // signed offset of any shared vertex owned by the generator.
                    first = OnCap(first);
                    last = OnCap(last);
                    corner = OnCap(corner);
                    far = OnCap(far);
                }
                var leg = far.OffsetFrom(corner);
                var shift = contact.OffsetFrom(corner);
                if (!FollowsBoxSegment(line, first, last, tolerance) ||
                    !leg.TryGetLengthAndDirection(out var length, out var direction) || shift.Cross(direction).Length > tolerance / 2)
                    return false;
                var distance = shift.Dot(direction);
                return extends ? distance < -tolerance && direction.Cross(axis).Length <= AngularRoundoff :
                    distance > tolerance && distance < length - tolerance;

                Point3d OnCap(Point3d point)
                {
                    var uv = plane.GetParameters(point);
                    return plane.Evaluate(uv.X, uv.Y);
                }
            }
        }
    }

    private static bool IsTangentEndPlane(PlanarSurface3d plane, Point3d corner, Circle3d circle, double tolerance)
    {
        var axis = circle.Frame.ZAxis;
        var fromAxis = corner.OffsetFrom(circle.Center);
        var radial = fromAxis.Subtract(axis.Scale(fromAxis.Dot(axis)));
        return plane.AxisU.Cross(plane.AxisV).TryNormalizeDirection(out var normal) &&
            radial.TryNormalizeDirection(out var outward) && outward.Cross(normal).Length <= 8 * AngularRoundoff &&
            Math.Abs(corner.GetSignedProjection(plane.Origin, normal)) <= tolerance / 64 &&
            Math.Abs(radial.Length - circle.Radius) <= tolerance / 64;
    }

    private static bool ClearsBossRootWall(Brep body, BrepFaceId wall, BrepEdgeId seam, BossRootPiece first, BossRootPiece last,
        double tolerance)
    {
        var axis = new RoundedVector3d(first.Label.Frame.ZAxis);
        var station = new RoundedVector3d(first.Label.Frame.Origin);
        foreach (var id in body.GetFaceEdgeIds(wall))
        {
            if (id == first.Guide || id == last.Guide || id == first.End.First || id == last.End.First || id == seam)
                continue;
            var edge = body.GetEdge(id);
            if (BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval) is not { } form)
                return false;
            var low = double.PositiveInfinity;
            var high = double.NegativeInfinity;
            foreach (var point in form.ControlPoints)
            {
                var projection = (new RoundedVector3d(point) - station).Dot(axis);
                low = Math.Min(low, projection.Low);
                high = Math.Max(high, projection.High);
            }
            if (!(low > tolerance || high < -tolerance))
                return false;
        }
        return true;
    }
}
