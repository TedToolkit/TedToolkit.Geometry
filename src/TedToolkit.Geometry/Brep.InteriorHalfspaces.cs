// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the plane and cylinder separation stages in query/contact.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private static bool HasSeparatingSupport(InteriorOperand a, InteriorOperand b, double scale, CancellationToken cancellationToken)
    {
        var epsilon = Math.Min(1e-11 * scale, 1e-7);
        var planes = new List<Plane3d>();
        var directions = new List<Vector3d>();
        var cylinders = new List<InteriorCylinder>();
        foreach (var face in a.Faces.Concat(b.Faces))
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (planes.Count < 64 && face.Support is { } support)
            {
                var normal = support.Plane.Normal;
                var origin = ContactFoot(support.Plane, face.Bounds.Midpoint);
                if (origin.IsFinite && !planes.Any(plane => Math.Abs(plane.Normal.Dot(normal)) > 1 - 1e-12 &&
                    Math.Abs(plane.Origin.OffsetFrom(origin).Dot(normal)) <= epsilon))
                {
                    var plane = new Plane3d(origin, normal);
                    planes.Add(plane);
                    var limit = epsilon + CertifiedGeometry.Gamma(32) * origin.OffsetFrom(default).Length;
                    if (OnOppositePlaneSides(a, b, plane, limit, cancellationToken))
                        return true;
                }
                if (!directions.Any(value => Math.Abs(value.Dot(normal)) > 1 - 1e-6))
                {
                    directions.Add(normal);
                    if (HullProjectionsSeparate(a, b, normal, cancellationToken))
                        return true;
                }
            }
            else if (cylinders.Count < 32 && face.Cylinder is { } cylinder)
            {
                var axis = cylinder.Frame.ZAxis;
                var origin = cylinder.Frame.Origin;
                origin = origin.Along(axis, face.Bounds.Midpoint.OffsetFrom(origin).Dot(axis));
                if (!origin.IsFinite || cylinders.Any(prior => Math.Abs(prior.Axis.Dot(axis)) > 1 - 1e-12 &&
                    Math.Abs(prior.Radius - cylinder.Radius) <= epsilon && prior.Project(origin).Length <= epsilon))
                    continue;
                var local = new InteriorCylinder(origin, axis, cylinder.Frame.XAxis, cylinder.Frame.YAxis, cylinder.Radius,
                    epsilon + CertifiedGeometry.Gamma(32) * origin.OffsetFrom(default).Length);
                if (!(local.Epsilon < local.Radius))
                    continue;
                cylinders.Add(local);
            }
        }
        foreach (var cylinder in cylinders)
            if (OnCylinderSide(a, cylinder, true, cancellationToken) && OnCylinderSide(b, cylinder, false, cancellationToken) ||
                OnCylinderSide(b, cylinder, true, cancellationToken) && OnCylinderSide(a, cylinder, false, cancellationToken))
                return true;
        return false;
    }

    private static bool HullProjectionsSeparate(InteriorOperand a, InteriorOperand b, Vector3d axis,
        CancellationToken cancellationToken)
    {
        var origin = a.Bounds.Union(b.Bounds).Midpoint;
        var opposite = axis.Scale(-1);
        var first = Project(a);
        var second = Project(b);
        return first.Upper <= -second.Reverse || second.Upper <= -first.Reverse;

        (double Upper, double Reverse) Project(InteriorOperand operand)
        {
            var upper = double.NegativeInfinity;
            var reverse = double.NegativeInfinity;
            foreach (var face in operand.Faces)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (face.Support is not null)
                    foreach (var point in face.Bounds.GetCorners())
                        Include(point);
                else
                    foreach (var point in face.Entity.Surface.ControlPoints)
                        Include(point);
            }
            return (upper, reverse);

            void Include(Point3d point)
            {
                upper = Math.Max(upper, ProjectUpperBound(point, origin, axis));
                reverse = Math.Max(reverse, ProjectUpperBound(point, origin, opposite));
            }
        }
    }

    private static bool OnOppositePlaneSides(InteriorOperand a, InteriorOperand b, Plane3d plane, double limit,
        CancellationToken cancellationToken)
    {
        if (!double.IsFinite(limit))
            return false;
        var opposite = plane with { Normal = plane.Normal.Scale(-1) };
        return BodyOnPlaneSide(a, plane, limit, cancellationToken) && BodyOnPlaneSide(b, opposite, limit, cancellationToken) ||
            BodyOnPlaneSide(b, plane, limit, cancellationToken) && BodyOnPlaneSide(a, opposite, limit, cancellationToken);
    }

    private static bool BodyOnPlaneSide(InteriorOperand operand, Plane3d plane, double limit, CancellationToken cancellationToken)
    {
        foreach (var face in operand.Faces)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!FaceOnPlaneSide(operand.Body, face, plane, limit))
                return false;
        }
        return true;
    }

    private static bool FaceOnPlaneSide(Brep body, InteriorFace face, Plane3d plane, double limit)
    {
        var (point, normal) = plane;
        if (!face.Bounds.IsValid)
            return false;
        if (face.Bounds.GetCorners().All(corner => ProjectUpperBound(corner, point, normal) <= limit))
            return true;
        if (face.Entity.ProceduralBlend is not null || face.Entity.ProceduralSweep is not null ||
            face.Entity.DraftedSurface is not null)
            return false;
        var span = face.Bounds.Size.Length;
        var gamma = CertifiedGeometry.Gamma(8);
        if (face.Support is { } support)
        {
            var tilt = support.Plane.Normal.Cross(normal).Length;
            if (tilt * span <= limit)
            {
                var anchor = ContactFoot(support.Plane, face.Bounds.Midpoint);
                return ContactHeight(plane, anchor) + .5 * tilt * span + (support.Chart?.Resolution ?? 0) +
                    gamma * (span + anchor.OffsetFrom(point).Length) <= limit;
            }
            return BoundaryOnPlaneSide(body, face, plane, limit);
        }
        if (face.Cylinder is { } cylinder)
        {
            var axis = cylinder.Frame.ZAxis;
            var tilt = Math.Abs(axis.Dot(normal));
            if (tilt * span <= limit)
            {
                var origin = cylinder.Frame.Origin;
                var anchor = origin.Along(axis, face.Bounds.Midpoint.OffsetFrom(origin).Dot(axis));
                return ContactHeight(plane, anchor) + cylinder.Radius + .5 * span * tilt +
                    gamma * (cylinder.Radius + span + anchor.OffsetFrom(point).Length) <= limit;
            }
            var radial = cylinder.Radius * axis.Cross(normal).Length;
            if (radial <= limit && BoundaryOnPlaneSide(body, face, plane, limit - radial))
                return true;
        }
        if (face.Entity.SurfaceLabel is SphereFaceLabel sphere &&
            face.Entity.Surface.LiesOnAnalyticSupport(new SphereSurface3d(sphere.Frame, sphere.Radius)))
            return ContactHeight(plane, sphere.Frame.Origin) + sphere.Radius +
                gamma * (sphere.Radius + sphere.Frame.Origin.OffsetFrom(point).Length) <= limit;

        foreach (var p in face.Entity.Surface.ControlPoints)
            if (ProjectUpperBound(p, point, normal) > limit)
                return false;
        return true;
    }

    private static bool BoundaryOnPlaneSide(Brep body, InteriorFace face, Plane3d plane, double limit) =>
        CheckBoundaryEdges(body, face, (p, q) => ProjectUpperBound(p, plane.Origin, plane.Normal) <= limit &&
            ProjectUpperBound(q, plane.Origin, plane.Normal) <= limit, conic =>
            ContactHeight(plane, conic.Center) + double.Hypot(conic.U.Dot(plane.Normal), conic.V.Dot(plane.Normal)) +
            CertifiedGeometry.Gamma(8) * (conic.U.Length + conic.V.Length + conic.Center.OffsetFrom(plane.Origin).Length) <= limit);

    private static double ProjectUpperBound(Point3d point, Point3d origin, Vector3d unit)
    {
        var v = point.OffsetFrom(origin);
        var bound = unit.Dot(v) + CertifiedGeometry.Gamma(6) * v.Length;
        return double.IsFinite(bound) ? bound : double.PositiveInfinity;
    }

    private static bool OnCylinderSide(InteriorOperand operand, InteriorCylinder cylinder, bool inside, CancellationToken cancellationToken)
    {
        var limit = inside ? cylinder.Radius + cylinder.Epsilon : cylinder.Radius - cylinder.Epsilon;
        foreach (var face in operand.Faces)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!FaceOnCylinderSide(operand.Body, face, cylinder, limit, inside))
                return false;
        }
        return true;
    }

    private static bool FaceOnCylinderSide(Brep body, InteriorFace face, InteriorCylinder target, double limit, bool inside)
    {
        var side = inside ? 1d : -1d;
        if (!face.Bounds.IsValid)
            return false;
        if (target.BoxRadialBound(face.Bounds, inside) * side <= limit * side)
            return true;
        var span = face.Bounds.Size.Length;
        var gamma = CertifiedGeometry.Gamma(8);
        if (face.Cylinder is { } cylinder)
        {
            var frame = cylinder.Frame;
            var axis = frame.ZAxis;
            var anchor = frame.Origin.Along(axis, face.Bounds.Midpoint.OffsetFrom(frame.Origin).Dot(axis));
            var distance = target.Project(anchor).Length;
            var error = distance + .5 * span * axis.Cross(target.Axis).Length + gamma * (span + distance + cylinder.Radius);
            return side * cylinder.Radius + error <= side * limit;
        }
        if (face.Support is not { } support)
            return false;

        if (inside)
            return CheckBoundaryEdges(body, face, (p, q) => Math.Max(target.Project(p).Length, target.Project(q).Length) <= limit,
                conic => ReadConicRadius(conic, upper: true) <= limit);

        var plane = support.Plane;
        var sin = Math.Abs(plane.Normal.Dot(target.Axis));
        if (sin * span <= target.Epsilon)
        {
            var anchor = target.Origin.Along(target.Axis, face.Bounds.Midpoint.OffsetFrom(target.Origin).Dot(target.Axis));
            var offset = plane.Origin.OffsetFrom(anchor);
            return Math.Abs(plane.Normal.Dot(offset)) - .5 * span * sin - gamma * (span + offset.Length) >= limit;
        }
        if (sin <= 1 - 1e-12 || plane.Normal.Cross(target.Axis).Length * target.Radius > target.Epsilon)
            return false;
        var at = plane.Origin.OffsetFrom(target.Origin).Dot(plane.Normal) / target.Axis.Dot(plane.Normal);
        var center = target.Origin.Along(target.Axis, at);
        var uv = support.ParametersAt(center);
        return body.ClassifyFaceUv(face.Id, uv, target.Epsilon).Location == BrepFacePointLocation.Outside &&
            CheckBoundaryEdges(body, face, (p, q) => InteriorSegmentDistance(default, target.Project(p), target.Project(q)) >= limit,
                conic => ReadConicRadius(conic, upper: false) >= limit,
                edge => target.BoxRadialBound(body.GetEdgeBounds(edge), false) >= limit);

        double ReadConicRadius(InteriorConic conic, bool upper)
        {
            var a = target.ProjectVector(conic.U);
            var b = target.ProjectVector(conic.V);
            var aa = a.LengthSquared;
            var bb = b.LengthSquared;
            var mid = (aa + bb) / 2;
            var swing = double.Hypot((aa - bb) / 2, a.Dot(b));
            var min = Math.Sqrt(Math.Max(0, mid - swing));
            var max = Math.Sqrt(Math.Max(0, mid + swing));
            var distance = target.Project(conic.Center).Length;
            var error = gamma * (conic.U.Length + conic.V.Length + distance);
            return upper ? distance + max + error : Math.Max(min - distance, distance - max) - error;
        }
    }

    private static bool CheckBoundaryEdges(Brep body, InteriorFace face, Func<Point3d, Point3d, bool> checkLine,
        Func<InteriorConic, bool> checkConic, Func<BrepEdgeId, bool>? checkOther = null)
    {
        foreach (var id in face.Edges)
        {
            var edge = body.GetEdge(id);
            if (IsInteriorLine(edge) && edge.StartVertex is { } start && edge.EndVertex is { } end)
            {
                if (!checkLine(body.GetVertex(start).Point, body.GetVertex(end).Point))
                    return false;
            }
            else if (TryReadInteriorConic(edge) is { } conic)
            {
                if (!checkConic(conic))
                    return false;
            }
            else if (checkOther?.Invoke(id) != true)
                return false;
        }
        return face.Edges.Length > 0;
    }

    private static bool IsInteriorLine(BrepEdge edge) => edge.Curve is Line3d or LineSegment3d or BSplineCurve { Degree: 1, ControlPoints.Length: 2 };

    private static InteriorConic? TryReadInteriorConic(BrepEdge edge)
    {
        if (Definition(edge.Curve) is { } direct)
            return new(direct.Frame.Origin, direct.Frame.XAxis.Scale(direct.X), direct.Frame.YAxis.Scale(direct.Y));
        if (Definition(edge.CurveLabel) is { } label && HomogeneousBSplineCurve.MatchesConic(edge.Curve, label.Frame, label.X, label.Y))
            return new(label.Frame.Origin, label.Frame.XAxis.Scale(label.X), label.Frame.YAxis.Scale(label.Y));
        if (edge.Curve is BSplineCurve or HomogeneousBSplineCurve && edge.Interval.Length > 0 &&
            Circle3d.TryCreateThroughPoints(edge.Curve.Evaluate(edge.Interval.Min), edge.Curve.Evaluate(edge.Interval.Evaluate(.25)),
                edge.Curve.Evaluate(edge.Interval.Midpoint), out var circle) &&
            HomogeneousBSplineCurve.MatchesConic(edge.Curve, circle.Frame, circle.Radius, circle.Radius))
            return new(circle.Center, circle.Frame.XAxis.Scale(circle.Radius), circle.Frame.YAxis.Scale(circle.Radius));
        return null;

        static (Frame3d Frame, double X, double Y)? Definition(ICurve3d? curve) => curve switch
        {
            Circle3d circle => (circle.Frame, circle.Radius, circle.Radius),
            CircularArc3d arc => (arc.Circle.Frame, arc.Circle.Radius, arc.Circle.Radius),
            Ellipse3d ellipse => (ellipse.Frame, ellipse.XRadius, ellipse.YRadius),
            EllipticalArc3d arc => (arc.Ellipse.Frame, arc.Ellipse.XRadius, arc.Ellipse.YRadius),
            _ => null,
        };
    }

    private readonly record struct InteriorConic(Point3d Center, Vector3d U, Vector3d V);

    private readonly record struct InteriorCylinder(Point3d Origin, Vector3d Axis, Vector3d U, Vector3d V, double Radius, double Epsilon)
    {
        internal Vector2d Project(Point3d point) => ProjectVector(point.OffsetFrom(Origin));
        internal Vector2d ProjectVector(Vector3d direction) => new(direction.Dot(U), direction.Dot(V));

        internal double BoxRadialBound(Bounds3d box, bool upper)
        {
            var uv = Bounds2d.Empty;
            var max = 0d;
            foreach (var corner in box.GetCorners())
            {
                var p = Project(corner);
                uv = uv.Include(new(p.X, p.Y));
                max = Math.Max(max, p.Length);
            }
            var error = CertifiedGeometry.Gamma(8) * (box.Size.Length + box.Midpoint.OffsetFrom(Origin).Length);
            return upper ? max + error : Math.Max(0, double.Hypot(uv.U.DistanceTo(0), uv.V.DistanceTo(0)) - error);
        }
    }
}
