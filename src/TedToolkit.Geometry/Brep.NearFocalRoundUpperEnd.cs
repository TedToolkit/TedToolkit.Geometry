// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the planar continuation and End region in blend/blend_corner/topology/end_smooth.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private sealed record FocalEndCut(BSplineCurve Curve, BSplineCurve OwnerTrim, ICurve3d EndTrim);

    private sealed record NearFocalUpperClosure(BSplineSurface Form, TorusFaceLabel Label, ICurve3d PlaneRail, ICurve3d PocketRail,
        BSplineCurve Transition, BSplineCurve EndSection, ICurve3d EndSectionTrim, PlanarSurface3d EndPlane, Bounds2d EndDomain,
        FocalEndCut PlaneCut, FocalEndCut PocketCut);

    private NearFocalUpperClosure? PrepareNearFocalUpperClosure(NearFocalRoundPair pair, double radius, double tolerance,
        CancellationToken token)
    {
        token.ThrowIfCancellationRequested();
        var held = pair.UpperEnd;
        var outside = GetFace(held.PlaneFace);
        var cavity = GetFace(pair.Pocket);
        if (outside is not { Plane: not null } || GetFace(pair.Cylinder.OuterFace).SurfaceLabel is not CylinderFaceLabel tube ||
            cavity.SurfaceLabel is not SphereFaceLabel sphere)
            return null;

        var axis = held.Radial;
        var center = sphere.Frame.Origin;
        var normal = held.EndPlane.Normal;
        var reach = tolerance / 32;
        if (Math.Abs(center.OffsetFrom(held.EndPlane.Origin).Dot(normal)) > reach || Math.Abs(axis.Dot(normal)) > reach ||
            !axis.Cross(normal).TryNormalizeDirection(out var terminalRadial))
            return null;
        var reduced = tube.Radius - radius;
        var expanded = sphere.Radius + radius;
        var planeStation = tube.Frame.Origin.Along(axis, reduced);
        var local = tube.Frame.ToLocal(center);
        var transverse = tube.Frame.ToLocal(planeStation);
        var radicand = expanded * expanded - Math.Pow(local.X - transverse.X, 2) - Math.Pow(local.Y - transverse.Y, 2);
        if (!(reduced > 0 && radicand > 0))
            return null;
        var startBall = planeStation.Along(tube.Frame.ZAxis, local.Z + Math.Sqrt(radicand));
        var origin = center.Along(axis, startBall.OffsetFrom(center).Dot(axis));
        var radial = startBall.OffsetFrom(origin);
        if (!radial.TryNormalizeDirection(out var startRadial))
            return null;
        if (startRadial.Dot(terminalRadial) < 0)
            terminalRadial = terminalRadial.Scale(-1);
        var sweep = Math.Atan2(startRadial.Cross(terminalRadial).Dot(axis), startRadial.Dot(terminalRadial));
        if (!(sweep > 0 && sweep < Math.PI / 2) || !Frame3d.TryCreateFromStep(origin, axis, startRadial, out var torusFrame))
            return null;

        var first = CircularSection(startBall);
        var last = CircularSection(origin.Along(terminalRadial, radial.Length));
        var form = BSplineSurface.CreateRevolutionSector(first, torusFrame, new(0, sweep * 180 / Math.PI));
        var clock = form.ActiveSurfaceBounds.U;
        var sectionClock = new ParameterInterval(0, 1);
        var incoming = pair.Cylinder.Form.CreateIsoCurveAtU(pair.Cylinder.Clock.Max);
        var terminal = form.CreateIsoCurveAtU(clock.Max);
        if (!form.LiesOnAnalyticSupport(new ToroidalSurface3d(torusFrame, radial.Length, radius)) ||
            !incoming.TryBoundCorrespondenceGap(sectionClock, first, sectionClock, out var inlet, cancellationToken: token) || !(inlet <= reach) ||
            !terminal.TryBoundCorrespondenceGap(sectionClock, last, sectionClock, out var outlet, cancellationToken: token) || !(outlet <= reach) ||
            !TryPrepareNearFocalTrim(form.CreateIsoCurveAtV(0), outside, tolerance, token, out var planeRail, out _) ||
            !TryPrepareNearFocalTrim(form.CreateIsoCurveAtV(1), cavity, tolerance, token, out var pocketRail, out _))
            return null;

        var corner = GetVertex(held.Vertex).Point;
        var outerEnd = terminal.Evaluate(sectionClock.Min);
        var innerEnd = terminal.Evaluate(sectionClock.Max);
        var extent = Math.Max(outerEnd.OffsetFrom(corner).Length, innerEnd.OffsetFrom(corner).Length) * 2;
        if (!(extent > tolerance && double.IsFinite(extent)) ||
            !Frame3d.TryCreateFromStep(held.EndPlane.Origin, normal, outerEnd.OffsetFrom(corner), out var endFrame) ||
            !corner.OffsetFrom(center).TryNormalizeDirection(out var a) || !innerEnd.OffsetFrom(center).TryNormalizeDirection(out var b) ||
            !a.Cross(b).TryNormalizeDirection(out var circleAxis) || !(a.Dot(b) > 0) ||
            !Frame3d.TryCreateFromStep(center, circleAxis, a, out var circle))
            return null;
        var endPlane = new PlanarSurface3d(endFrame.Origin, endFrame.XAxis, endFrame.YAxis);
        var endDomain = new Bounds2d(-extent, -extent, extent, extent);
        var cap = new BrepFace(endPlane, endDomain, []);
        var line = new LineSegment3d(corner, outerEnd).ToBSplineCurve();
        var arc = new CircularArc3d(new Circle3d(circle, sphere.Radius), 0, Math.Atan2(a.Cross(b).Length, a.Dot(b))).ToBSplineCurve();
        var arcControls = arc.ControlPoints.ToArray();
        arcControls[0] = corner;
        arcControls[^1] = innerEnd;
        arc = BSplineCurve.FromControlNet(arc.Degree, arcControls, arc.Knots, arc.Weights);
        if (!TryPrepareNearFocalTrim(terminal, cap, tolerance, token, out var terminalTrim, out _) ||
            StockCut(held.PlaneFace, line) is not { } planeCut || StockCut(pair.Pocket, arc) is not { } pocketCut)
            return null;
        return new(form, new(torusFrame, radial.Length, radius, Math.PI / 2), planeRail, pocketRail, incoming,
            terminal, terminalTrim, endPlane, endDomain, planeCut, pocketCut);

        BSplineCurve CircularSection(Point3d ball)
        {
            var inward = center.OffsetFrom(ball).Divide(expanded);
            var weight = Math.Sqrt((1 + axis.Dot(inward)) / 2);
            return BSplineCurve.FromControlNet(2,
                [ball.Along(axis, radius), ball.Along(axis.Add(inward), radius / (2 * weight * weight)), ball.Along(inward, radius)],
                [0, 0, 0, 1, 1, 1], [1, weight, 1]);
        }

        FocalEndCut? StockCut(BrepFaceId id, BSplineCurve curve)
        {
            var owner = GetFace(id);
            var range = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
            if (!TryPrepareNearFocalTrim(curve, owner, tolerance, token, out var candidate, out _) ||
                !TryPrepareNearFocalTrim(curve, cap, tolerance, token, out var onEnd, out _) ||
                BrepCurveGeometry.ReadExactAffineSpline(candidate, range) is not { } onOwner)
                return null;
            var location = ClassifyFaceCurve(id, new CurveOnSurface(owner.Surface, onOwner), tolerance, token);
            return location.Intervals is [var span] && span.Parameters == range && span.Start.Classification.Vertex == held.Vertex &&
                span.Midpoint.Classification.Location == BrepFacePointLocation.Interior && span.End.Classification.Location == BrepFacePointLocation.Interior
                ? new(curve, onOwner, onEnd) : null;
        }
    }
}
