// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the curved and planar cliff sections of solidcore-ops/tests/tangent_rollover.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal sealed record CircularCliffSection(BrepFaceId Face, BrepEdgeId BaseEdge, BSplineSurface Support,
        SplineSurfaceIntersectionCurve Trace);

    internal sealed record CircularCliffEnd(BrepVertexId Corner, Point3d BaseJunction, CircularCliffSection Root,
        CircularCliffSection? Side, BrepFaceId? AdjacentPlane)
    {
        internal Point3d OnCylinder => Root.Trace.Curve.Evaluate(Root.Trace.Curve.DomainStart);
        internal Point3d OnCap => Side is { } side ? side.Trace.Curve.Evaluate(side.Trace.Curve.DomainEnd) :
            Root.Trace.Curve.Evaluate(Root.Trace.Curve.DomainEnd);
        internal Point3d OnRootBoundary => Root.Trace.Curve.Evaluate(Root.Trace.Curve.DomainEnd);
    }

    internal sealed record CircularCliffRound(BrepFaceId Wall, BrepFaceId Cap, Brep Sheet, TorusFaceLabel Label,
        BSplineCurve CylinderRail, BSplineCurve CapRail, BSplineCurve[] WallTrims, CircularCliffEnd Start, CircularCliffEnd End)
    {
        internal BSplineSurface Surface => Sheet.GetFace(new(0)).Surface;
    }

    internal static bool TryPrepareCircularCliffRound(Brep body, BrepEdgeId guide, double radius, double tolerance,
        [NotNullWhen(true)] out CircularCliffRound? round, CancellationToken cancellationToken = default)
    {
        round = null;
        cancellationToken.ThrowIfCancellationRequested();
        var edge = body.GetEdge(guide);
        var uses = body.GetRadialEdgeUses(guide);
        if (uses.Length != 2 || uses[0].Face == uses[1].Face || !(radius > tolerance) ||
            edge.StartVertex is not { } first || edge.EndVertex is not { } last || first == last ||
            !TryReadOpenCircle(edge, tolerance / 8, out var circle, out var sweep))
            return false;
        var wall = uses[0].Face;
        var cap = uses[1].Face;
        if (body.GetFace(wall).SurfaceLabel is not CylinderFaceLabel)
            (wall, cap) = (cap, wall);
        if (body.GetFace(wall).SurfaceLabel is not CylinderFaceLabel cylinder ||
            ReadCliffPlane(body.GetFace(cap)) is not { } capPlane ||
            Math.Abs(cylinder.Radius - circle.Radius) > tolerance / 8)
            return false;
        var capNormal = capPlane.AxisU.Cross(capPlane.AxisV);
        if ((cylinder.Frame.ZAxis.Cross(circle.Frame.ZAxis).Length > AngularRoundoff ||
                capNormal.Cross(circle.Frame.ZAxis).Length > AngularRoundoff * capNormal.Length) &&
            !TryReadCliffCircleOnSupports(edge, cylinder, capPlane, capNormal, circle, out circle, out sweep))
            return false;
        var cylinderCenter = cylinder.Frame.ToLocal(circle.Center);
        if (double.Hypot(cylinderCenter.X, cylinderCenter.Y) > tolerance / 8 ||
            !TryReadOpenCap(body, wall, cap, guide, first, out var start) ||
            !TryReadOpenCap(body, wall, cap, guide, last, out var end) ||
            start.Id == end.Id || body.GetFace(start.Id).SurfaceLabel is not CylinderFaceLabel ||
            body.GetFace(end.Id).SurfaceLabel is not CylinderFaceLabel)
            return false;
        try
        {
            if (!body.TryTraceRollingBallSpine(guide, radius, out var spine, tolerance / 16) ||
                !spine.TryEvaluate(edge.Interval.Min, out var station))
                return false;
            var rise = station.Center.OffsetFrom(circle.Center).Dot(circle.Frame.ZAxis);
            var major = cylinder.Radius + radius;
            var radial = station.Center.OffsetFrom(circle.Center.Along(circle.Frame.ZAxis, rise));
            if (Math.Abs(Math.Abs(rise) - radius) > tolerance / 4 || Math.Abs(radial.Length - major) > tolerance / 4)
                return false;
            var axis = circle.Frame.ZAxis;
            var reverse = rise < 0;
            if (reverse)
            {
                axis = axis.Scale(-1);
                (first, last) = (last, first);
                (start, end) = (end, start);
            }
            if (!Frame3d.TryCreateFromStep(circle.Center.Along(axis, radius), axis,
                    body.GetVertex(first).Point.OffsetFrom(circle.Center), out var frame))
                return false;
            var label = new TorusFaceLabel(frame, major, radius, Math.PI);
            var form = SurfaceSplineForm.CreateOnOwnArcs(label, new(0, 0, sweep, Math.PI / 2));
            if (!TryMakeCircularCliffTorus(body, wall, guide, label, form, reverse, tolerance, out var surface,
                    out var cylinderRail, out var wallTrims) ||
                !TryPrepareCircularCliffEnd(body, cap, first, start, label, form, surface, cylinderRail, true,
                    tolerance, cancellationToken, out var a) ||
                !TryPrepareCircularCliffEnd(body, cap, last, end, label, form, surface, cylinderRail, false,
                    tolerance, cancellationToken, out var b))
                return false;
            var aUv = ReadEndUv(a);
            var bUv = ReadEndUv(b);
            var bounds = surface.ActiveSurfaceBounds;
            if (!(aUv.X < bUv.X) || Math.Abs(aUv.Y - bUv.Y) > FaceUvRegion.ReadResolution(bounds))
                return false;
            Span<BrepFaceId> sides = stackalloc BrepFaceId[2];
            var sideCount = 0;
            if (a.AdjacentPlane is { } startPlane)
                sides[sideCount++] = startPlane;
            if (b.AdjacentPlane is { } endPlane)
                sides[sideCount++] = endPlane;
            if (!ClearsOpenRoundFaces(body, wall, cap, a.Root.Face, b.Root.Face, surface, tolerance, label, sides[..sideCount]))
                return false;
            var capRail = surface.CreateIsoCurveAtV(bounds.V.Max, new(aUv.X, bUv.X));
            if (!TryBuildCircularCliffSheet(surface, label, cylinderRail, capRail, a, b, tolerance, cancellationToken, out var sheet))
                return false;
            round = new(wall, cap, sheet, label, cylinderRail, capRail, wallTrims, a, b);
            return true;
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or NotSupportedException)
        {
            return false;
        }

        static Point3d ReadEndUv(CircularCliffEnd end)
        {
            var curve = (end.Side ?? end.Root).Trace.FirstParameters;
            return curve.Evaluate(curve.DomainEnd, SplineKnotSide.Left);
        }
    }

    private static bool TryReadCliffCircleOnSupports(BrepEdge edge, CylinderFaceLabel cylinder, PlanarSurface3d cap,
        Vector3d normal, Circle3d estimate, out Circle3d circle, out double sweep)
    {
        circle = default;
        sweep = 0;
        var axis = cylinder.Frame.ZAxis;
        if (normal.Cross(axis).Length > AngularRoundoff * normal.Length || edge.Curve is CircularArc3d)
            return false;
        if (axis.Dot(estimate.Frame.ZAxis) < 0)
            axis = axis.Scale(-1);

        // A short spline guide can amplify roundoff when its circle is reconstructed.
        // Use the cap/cylinder intersection only after proving the entire guide on it.
        var origin = cylinder.Frame.Origin;
        var center = origin.Along(axis, cap.Origin.OffsetFrom(origin).Dot(normal) / axis.Dot(normal));
        var first = edge.Curve.Evaluate(edge.Interval.Min);
        var guide = edge.Curve as BSplineCurve;
        if (guide is null && edge.Curve is HomogeneousBSplineCurve homogeneous)
            homogeneous.TryToBSplineCurve(out guide);
        if (guide is null || !Frame3d.TryCreateFromStep(center, axis, first.OffsetFrom(center), out var frame) ||
            !HomogeneousBSplineCurve.TryMeasureConicSweep(guide.Extract(edge.Interval), frame, cylinder.Radius,
                cylinder.Radius, out sweep) || !(sweep < Math.Tau))
            return false;
        circle = new(frame, cylinder.Radius);
        return true;
    }

    private static bool TryMakeCircularCliffTorus(Brep body, BrepFaceId wall, BrepEdgeId guide, TorusFaceLabel label,
        SurfaceSplineForm form, bool reverse, double tolerance, [NotNullWhen(true)] out BSplineSurface? torus,
        [NotNullWhen(true)] out BSplineCurve? rail, [NotNullWhen(true)] out BSplineCurve[]? trims)
    {
        torus = null;
        rail = null;
        trims = null;
        var face = body.GetFace(wall);
        var surface = face.Surface;
        var radial = body.GetRadialEdgeUses(guide);
        var use = radial[0].Face == wall ? radial[0] : radial[1];
        var trim = body.GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex).ParameterCurve;
        if (!TryReadOpenIsoTrim(surface, trim, out var first, out var last))
            return false;
        if (reverse)
            (first, last) = (last, first);
        var angularU = first.Y == last.Y;
        var bounds = surface.ActiveSurfaceBounds;
        var axial = angularU ? bounds.V : bounds.U;
        var angular = angularU ? bounds.U : bounds.V;
        var knots = angularU ? surface.KnotsU : surface.KnotsV;
        var lo = SnapOpenParameter(angularU ? first.X : first.Y, angular, knots);
        var hi = SnapOpenParameter(angularU ? last.X : last.Y, angular, knots);
        var from = angularU ? first.Y : first.X;
        var axis = label.Frame.ZAxis;
        var bottom = Evaluate(lo, axial.Min);
        var length = Evaluate(lo, axial.Max).OffsetFrom(bottom).Dot(axis);
        if (lo == hi || Math.Abs(length) <= tolerance)
            return false;
        var to = axial.Evaluate(label.Frame.Origin.OffsetFrom(bottom).Dot(axis) / length);
        if (!axial.Contains(to) ||
            Math.Abs(label.Frame.Origin.OffsetFrom(Evaluate(lo, from)).Dot(axis) - label.MinorRadius) > tolerance / 8)
            return false;
        var range = new ParameterInterval(lo, hi);
        var angularCurve = angularU ? surface.CreateIsoCurveAtV(to, range) : surface.CreateIsoCurveAtU(to, range);
        rail = lo < hi ? angularCurve : angularCurve.Reverse();
        var profile = form.Spline.CreateIsoCurveAtU(form.ModeledDomain.U.Min, form.ModeledDomain.V);
        var tube = label.MajorRadius - label.MinorRadius;
        var rows = rail.ControlPoints.Length;
        var columns = profile.ControlPoints.Length;
        var controls = new Point3d[rows * columns];
        var weights = new double[controls.Length];
        for (var i = 0; i < rows; i++)
        {
            var radialControl = rail.ControlPoints[i].OffsetFrom(label.Frame.Origin);
            var railWeight = rail.Weights.IsEmpty ? 1 : rail.Weights[i];
            for (var j = 0; j < columns; j++)
            {
                var p = label.Frame.ToLocal(profile.ControlPoints[j]);
                controls[i * columns + j] = j == 0 ? rail.ControlPoints[i] :
                    label.Frame.Origin.Along(radialControl, p.X / tube).Along(axis, p.Z);
                weights[i * columns + j] = railWeight * profile.Weights[j];
            }
        }
        // Inherit the wall's circular basis so the stitched rail has the same parameters on both faces.
        torus = new(rail.Degree, profile.Degree, controls, rail.Knots, profile.Knots, weights);
        trims = [Line(Uv(lo, from), Uv(lo, to), new(0, 1)), Line(Uv(lo, to), Uv(hi, to), range),
            Line(Uv(hi, to), Uv(hi, from), new(0, 1))];
        return true;

        Point3d Evaluate(double angle, double depth) => angularU ? surface.Evaluate(angle, depth) : surface.Evaluate(depth, angle);
        Point3d Uv(double angle, double depth) => angularU ? new(angle, depth, 0) : new(depth, angle, 0);
        static BSplineCurve Line(Point3d a, Point3d b, ParameterInterval range) =>
            new LineSegment3d(a, b).ToBSplineCurve().Reparameterize(range);
    }

    private static bool TryBuildCircularCliffSheet(BSplineSurface surface, TorusFaceLabel label, BSplineCurve cylinderRail,
        BSplineCurve capRail, CircularCliffEnd start, CircularCliffEnd end, double tolerance, CancellationToken cancellationToken,
        [NotNullWhen(true)] out Brep? sheet)
    {
        var v = surface.ActiveSurfaceBounds.V;
        var boundary = new List<SurfaceParameterEdgeUse>(6)
        {
            RailUse(cylinderRail, v.Min, reverse: false),
            SectionUse(end.Root, reverse: false),
        };
        if (end.Side is { } outer)
            boundary.Add(SectionUse(outer, reverse: false));
        boundary.Add(RailUse(capRail, v.Max, reverse: true));
        if (start.Side is { } inner)
            boundary.Add(SectionUse(inner, reverse: true));
        boundary.Add(SectionUse(start.Root, reverse: true));
        return Brep.TryBuildCliffSheet(surface, boundary.ToArray(), tolerance, cancellationToken, out sheet, label);

        static SurfaceParameterEdgeUse RailUse(BSplineCurve rail, double v, bool reverse)
        {
            var range = new ParameterInterval(rail.DomainStart, rail.DomainEnd);
            var uv = new LineSegment3d(new(range.Min, v, 0), new(range.Max, v, 0)).ToBSplineCurve().Reparameterize(range);
            return Brep.CliffUse(rail, uv, reverse);
        }

        static SurfaceParameterEdgeUse SectionUse(CircularCliffSection section, bool reverse) =>
            Brep.CliffUse(section.Trace.Curve, section.Trace.FirstParameters, reverse);
    }

    private static bool TryPrepareCircularCliffEnd(Brep body, BrepFaceId cap, BrepVertexId vertex, OpenCapSite site,
        TorusFaceLabel torus, SurfaceSplineForm form, BSplineSurface blend, BSplineCurve cylinderRail, bool first,
        double tolerance, CancellationToken cancellationToken,
        [NotNullWhen(true)] out CircularCliffEnd? end)
    {
        end = null;
        var rootFace = body.GetFace(site.Id);
        var frame = torus.Frame;
        var axis = frame.ZAxis;
        var radius = torus.MinorRadius;
        var major = torus.MajorRadius;
        var tube = major - radius;
        var at = body.GetVertex(vertex).Point;
        var w = site.SecondEnd;
        if (rootFace.SurfaceLabel is not CylinderFaceLabel root || root.Frame.ZAxis.Cross(axis).Length > AngularRoundoff)
            return false;
        var basePoint = frame.Origin.Along(axis, -radius);
        var rootCenter = root.Frame.Origin.Along(axis, basePoint.OffsetFrom(root.Frame.Origin).Dot(axis));
        var centerOffset = basePoint.OffsetFrom(rootCenter);
        var distance = centerOffset.Length;
        if (Math.Abs(distance - (tube + root.Radius)) > tolerance / 4 ||
            !centerOffset.TryNormalizeDirection(out var inward) ||
            at.OffsetFrom(rootCenter.Along(inward, root.Radius)).Length > tolerance / 4)
            return false;
        var boundary = w.OffsetFrom(rootCenter);
        if (Math.Abs(boundary.Length - root.Radius) > tolerance / 4 ||
            Math.Abs(boundary.Dot(axis)) > tolerance / 4 ||
            !boundary.Subtract(inward.Scale(boundary.Dot(inward))).TryNormalizeDirection(out var across))
            return false;
        var width = Math.Atan2(boundary.Dot(across), boundary.Dot(inward));
        var atBoundary = w.OffsetFrom(basePoint).Length;
        var crossesSide = atBoundary < major - tolerance / 8;
        var square = (major - tube) * (major + tube) / (4 * distance * root.Radius);
        if (!crossesSide && !(square > 0 && square <= 1 + AngularRoundoff))
            return false;
        var theta = crossesSide ? width : 2 * Math.Asin(Math.Sqrt(Math.Min(1, square)));
        if (!(theta > AngularRoundoff && theta <= width + AngularRoundoff))
            return false;

        var crest = at.Along(axis, radius);
        var support = crossesSide ? ReadCliffSupport(rootFace, radius, cancellationToken) :
            ExtendCliffCylinderChart(rootFace.Surface, axis, radius);
        if (support is null)
            return false;
        var rootEnd = RootPoint(theta);
        var rootSection = Fit(site.Id, site.Second, support, new(0, theta), RootPoint);
        var haveSide = TryReadCircularCliffSide(body, cap, site, out var sideId, out var sideEdge, out var tangent, out var available);
        CircularCliffSection? side = null;
        if (crossesSide)
        {
            if (!haveSide || ReadCliffSupport(body.GetFace(sideId), radius, cancellationToken) is not { } sideSupport)
                return false;
            var fromCenter = w.OffsetFrom(basePoint);
            var linear = fromCenter.Dot(tangent);
            var delta = (major - atBoundary) * (major + atBoundary);
            var run = delta / (Math.Sqrt(linear * linear + delta) + linear);
            if (!(run > tolerance && run < available - tolerance))
                return false;
            side = Fit(sideId, sideEdge, sideSupport, new(0, run), SidePoint);

            Point3d SidePoint(double t)
            {
                if (t == 0)
                    return rootEnd;
                var p = w.Along(tangent, t);
                var rho = p.OffsetFrom(basePoint).Length;
                return p.Along(axis, t == run ? 0 : Height(rho, rho - tube));
            }
        }
        if (rootSection.Trace.Curve.Evaluate(rootSection.Trace.Curve.DomainStart).OffsetFrom(crest).Length > tolerance / 4)
            return false;
        end = new(vertex, w, rootSection, side, haveSide ? sideId : null);
        return true;

        Point3d RootPoint(double t)
        {
            if (t == 0)
                return crest;
            var (sin, cos) = Math.SinCos(t);
            var half = Math.Sin(t / 2);
            // The squared difference remains resolvable where the two cylinders are tangent.
            var radialSquare = 4 * distance * root.Radius * half * half;
            var rho = Math.Sqrt(tube * tube + radialSquare);
            var p = rootCenter.Along(inward, root.Radius * cos).Along(across, root.Radius * sin);
            return p.Along(axis, !crossesSide && t == theta ? 0 : Height(rho, radialSquare / (rho + tube)));
        }

        double Height(double rho, double fromTube)
        {
            var descent = Math.Sqrt(Math.Max(0, fromTube * (major + radius - rho)));
            var inside = major - rho;
            return inside * inside / (radius + descent);
        }

        CircularCliffSection Fit(BrepFaceId face, BrepEdgeId baseEdge, BSplineSurface support, ParameterInterval interval,
            Func<double, Point3d> read)
        {
            var projector = new SurfaceProjector(support);
            var samples = new Dictionary<double, (Point2d Blend, Point2d Support)>();
            var trace = SurfaceIntersections.FitMonotoneSplineSection(blend, blend.ActiveSurfaceBounds,
                support, support.ActiveSurfaceBounds, basePoint, interval, ReadParameters, tolerance / 4);
            return new(face, baseEdge, support, trace);

            (Point2d, Point2d) ReadParameters(double t)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (samples.TryGetValue(t, out var cached))
                    return cached;
                var p = read(t);
                var projected = frame.ToLocal(p);
                var rho = double.Hypot(projected.X, projected.Y);
                var foot = frame.Origin.Along(frame.XAxis, projected.X * tube / rho).Along(frame.YAxis, projected.Y * tube / rho);
                var phi = Math.Atan2(-projected.Z, major - rho);
                var u = t == 0 && face == site.Id ? first ? cylinderRail.DomainStart : cylinderRail.DomainEnd :
                    cylinderRail.DropPoint(foot, new(CurvePointQuery.Closest, tolerance / 64)).Solution?.Parameters.Min ??
                    throw new ArithmeticException("The round station could not be located on the cylinder rail.");
                var uv = blend.ActiveSurfaceBounds.Clamp(new(u, form.ToSplineParameters(new(0, phi)).Y));
                if (!projector.TryProject(p, out var other, tolerance / 64) ||
                    blend.Evaluate(uv.X, uv.Y).OffsetFrom(p).Length > tolerance / 64)
                    throw new ArithmeticException("A circular cliff station lies outside its support charts.");
                samples.Add(t, (uv, other.Parameters));
                return (uv, other.Parameters);
            }
        }
    }

    private static BSplineSurface? ExtendCliffCylinderChart(BSplineSurface source, Vector3d axis, double distance)
    {
        var domain = source.ActiveSurfaceBounds;
        var (_, du, dv) = source.EvaluateWithDerivatives(domain.Midpoint.X, domain.Midpoint.Y);
        if (!du.TryNormalizeDirection(out var u) || !dv.TryNormalizeDirection(out var v))
            return null;
        var alongU = u.Cross(axis).Length <= AngularRoundoff;
        if (!alongU && v.Cross(axis).Length > AngularRoundoff)
            return null;
        var low = (alongU ? u : v).Dot(axis) < 0;
        var side = alongU ? (low ? SurfaceBoundarySides.MinimumU : SurfaceBoundarySides.MaximumU) :
            (low ? SurfaceBoundarySides.MinimumV : SurfaceBoundarySides.MaximumV);
        var continuation = source.ExtendBoundaryByCertifiedDistance(domain, distance, side, CertifiedSurfaceContinuation.Natural);
        return continuation.Status == CertifiedSurfaceExtensionStatus.Extended ? continuation.Surface as BSplineSurface : null;
    }

    private static bool TryReadCircularCliffSide(Brep body, BrepFaceId cap, OpenCapSite site, out BrepFaceId side, out BrepEdgeId sideEdge,
        out Vector3d direction, out double available)
    {
        side = default;
        sideEdge = default;
        direction = default;
        available = default;
        var rib = body.GetEdge(site.Second);
        if (rib.StartVertex is not { } first || rib.EndVertex is not { } last)
            return false;
        var corner = body.GetVertex(first).Point == site.SecondEnd ? first : last;
        BrepFaceId? wall = null;
        foreach (var id in body.GetFaceEdgeIds(site.Id))
        {
            var edge = body.GetEdge(id);
            if (id == site.Second || edge.StartVertex != corner && edge.EndVertex != corner)
                continue;
            var uses = body.GetRadialEdgeUses(id);
            if (uses.Length != 2 || uses[0].Face == uses[1].Face)
                return false;
            wall = uses[0].Face == site.Id ? uses[1].Face : uses[0].Face;
            break;
        }
        if (wall is not { } wallId || ReadCliffPlane(body.GetFace(wallId)) is null)
            return false;
        side = wallId;
        foreach (var id in body.GetFaceEdgeIds(cap))
        {
            var edge = body.GetEdge(id);
            var other = edge.StartVertex == corner ? edge.EndVertex : edge.EndVertex == corner ? edge.StartVertex : null;
            var uses = body.GetRadialEdgeUses(id);
            if (other is not { } vertex || uses.Length != 2 || uses[0].Face != side && uses[1].Face != side)
                continue;
            var far = body.GetVertex(vertex).Point;
            var forwards = edge.StartVertex == corner;
            if (BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval) is not { } curve ||
                !curve.TryReadOffsetLine(body.Tolerance / 8, out _) ||
                curve.Evaluate(forwards ? curve.DomainStart : curve.DomainEnd).OffsetFrom(site.SecondEnd).Length > body.Tolerance / 8 ||
                curve.Evaluate(forwards ? curve.DomainEnd : curve.DomainStart).OffsetFrom(far).Length > body.Tolerance / 8)
                return false;
            sideEdge = id;
            return far.OffsetFrom(site.SecondEnd).TryGetLengthAndDirection(out available, out direction);
        }
        return false;
    }

    private static PlanarSurface3d? ReadCliffPlane(BrepFace face) =>
        face.Plane ?? SurfaceParameterCurves.TryReadAffinePatch(face.Surface, relativeTolerance: 0);
}
