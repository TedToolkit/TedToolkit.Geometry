// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts fillet_exact.rs::{line_spine,class_surface,chord_implicit} and ExactRound::recertify.

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private static bool CertifyExactLine(ExactRoundFaceLabel definition, BSplineSurface form,
        RollingBallSupport first, RollingBallSupport second)
    {
        // The native cone kind can describe a zero-slope cylinder. The whole form still has to lie on the cylinder.
        if (definition.NetKind is not (ExactRoundNetKind.Cylinder or ExactRoundNetKind.Cone or ExactRoundNetKind.BSpline) ||
            !TryReadSupport(first, out var a) || !TryReadSupport(second, out var b))
            return false;
        var center = definition.ClassificationCenter;
        var tolerance = definition.ClassificationTolerance;
        var reach = Math.Max(tolerance, definition.Radius);
        if (!a.IsPlane)
            reach = Math.Max(reach, center.OffsetFrom(a.Origin).Length);
        if (!b.IsPlane)
            reach = Math.Max(reach, center.OffsetFrom(b.Origin).Length);
        if (!TryReadExactLineSpine(a, b, center, tolerance / reach, out var spine))
            return false;
        var frame = Frame3d.FromPlane(spine.Direction, 0).Translate(spine.Origin.OffsetFrom(default));
        return form.LiesOnAnalyticSupport(new CylinderSurface3d(frame, definition.Radius));
    }

    private static bool TryReadExactLineSpine(Support a, Support b, Point3d center, double angularTolerance, out Line3d spine)
    {
        spine = default;
        if (a.IsPlane && b.IsPlane)
            return a.Direction.Cross(b.Direction).Length > angularTolerance && TryReadSpine(a, b, center, out spine);
        if (a.IsPlane)
            (a, b) = (b, a);
        var axis = a.Direction;
        var ca = a.AxisPointAt(center);
        var radiusA = a.Radius + a.Offset;
        Point3d origin;
        Vector3d across;
        double height;
        if (b.IsPlane)
        {
            var d = b.Direction.Dot(axis);
            if (Math.Abs(d) > angularTolerance || !b.Direction.Subtract(axis.Scale(d)).TryNormalizeDirection(out across))
                return false;
            var shifted = b.Origin.Along(b.Direction, b.Offset);
            height = ca.OffsetFrom(shifted).Dot(across);
            origin = ca.Along(across, -height);
        }
        else
        {
            var shift = b.Origin.OffsetFrom(ca);
            var other = shift.Subtract(axis.Scale(shift.Dot(axis)));
            if (axis.Cross(b.Direction).Length > angularTolerance || !other.TryNormalizeDirection(out across))
                return false;
            var distance = other.Length;
            var radiusB = b.Radius + b.Offset;
            height = (distance * distance + radiusA * radiusA - radiusB * radiusB) / (2 * distance);
            origin = ca.Along(across, height);
        }
        var halfWidth = Math.Sqrt(Math.Max(0, (radiusA + height) * (radiusA - height)));
        var offset = axis.Cross(across);
        var p = origin.Along(offset, halfWidth);
        var q = origin.Along(offset, -halfWidth);
        var near = center.OffsetFrom(p).Length <= center.OffsetFrom(q).Length ? p : q;
        spine = new(near, axis);
        return near.IsFinite;
    }

    private static bool CertifyExactChord(ExactRoundFaceLabel definition, BSplineSurface form,
        RollingBallSupport first, RollingBallSupport second)
    {
        if (definition.Radius != 0 || !double.IsFinite(definition.Sagitta) ||
            definition.Chamfer is not { } sizes || !sizes.MatchesNormalOffsets(first.SignedOffset, second.SignedOffset) ||
            !TryReadSupport(first, out var a) || !TryReadSupport(second, out var b) || !a.IsPlane || !b.IsPlane)
            return false;
        var reach = Math.Max(Math.Abs(a.Offset), Math.Abs(b.Offset));
        var angularTolerance = definition.ClassificationTolerance / Math.Max(reach, definition.ClassificationTolerance);
        if (a.Direction.Cross(b.Direction).Length <= angularTolerance ||
            !TryReadSpine(a, b, definition.ClassificationCenter, out var spine))
            return false;

        var footA = spine.Origin.Along(a.Direction, -a.Distance(spine.Origin));
        var footB = spine.Origin.Along(b.Direction, -b.Distance(spine.Origin));
        if (definition.Sagitta != 0)
            return CertifyWeldBeadNet(definition, form, a, b, spine, footA, footB);
        if (definition.NetKind is not (ExactRoundNetKind.Plane or ExactRoundNetKind.BSpline))
            return false;
        if (!spine.Direction.Cross(footB.OffsetFrom(footA)).TryNormalizeDirection(out var normal))
            return false;
        var roundoff = 64 * (double.BitIncrement(1) - 1);
        foreach (var point in form.ControlPoints)
        {
            var scale = Math.Max(footA.MaximumMagnitude, point.MaximumMagnitude);
            if (Math.Abs(point.OffsetFrom(footA).Dot(normal)) > roundoff * scale)
                return false;
        }
        return true;
    }

    private static bool CertifyExactPoint(ExactRoundFaceLabel definition, BSplineSurface form,
        RollingBallSupport first, RollingBallSupport second)
    {
        if (definition.NetKind is not (ExactRoundNetKind.BallPatch or ExactRoundNetKind.Sphere or ExactRoundNetKind.BSpline) ||
            !TryReadRevolvedSupport(first.Surface, out var a) || !TryReadRevolvedSupport(second.Surface, out var b))
            return false;
        var tolerance = definition.ClassificationTolerance;
        var aCollapsed = OffsetCollapsesToCurve(a, first.SignedOffset, tolerance);
        var bCollapsed = OffsetCollapsesToCurve(b, second.SignedOffset, tolerance);
        Point3d center;
        if (aCollapsed && bCollapsed && a.Kind == BlendSupportKind.Cylinder && b.Kind == BlendSupportKind.Cylinder)
        {
            var firstAxis = new Line3d(a.Origin, a.Axis);
            var secondAxis = new Line3d(b.Origin, b.Axis);
            if (!firstAxis.TryGetClosestParameters(secondAxis, out var parameters))
                return false;
            var p = firstAxis.Evaluate(parameters.FirstParameter);
            var q = secondAxis.Evaluate(parameters.SecondParameter);
            if (p.OffsetFrom(q).Length > tolerance)
                return false;
            center = p.Midpoint(q);
        }
        else
        {
            var collapsed = aCollapsed ? a : b;
            var regular = aCollapsed ? b : a;
            if (!definition.BallOnCollapsedSupport || aCollapsed == bCollapsed || regular.Kind == BlendSupportKind.Torus ||
                IsCoaxialCollapsedLine(collapsed, regular, definition.ClassificationCenter, definition.Radius, tolerance) ||
                !TryReadCrossing(collapsed, regular, aCollapsed ? second.SignedOffset : first.SignedOffset,
                    definition.ClassificationCenter, tolerance, out center, out _, out _))
                return false;
        }

        var frame = Frame3d.Identity.Translate(center.OffsetFrom(default));
        return form.LiesOnAnalyticSupport(new SphereSurface3d(frame, definition.Radius));
    }

    private static bool IsCoaxialCollapsedLine(RevolvedSupport collapsed, RevolvedSupport regular, Point3d center,
        double radius, double tolerance)
    {
        if (collapsed.Kind != BlendSupportKind.Cylinder)
            return false;
        var reach = Math.Max(radius, center.OffsetFrom(collapsed.Origin).Length);
        if (regular.Kind != BlendSupportKind.Plane)
            reach = Math.Max(reach, center.OffsetFrom(regular.Origin).Length);
        var alignment = collapsed.Axis.Cross(regular.Axis).Length <= tolerance / Math.Max(reach, tolerance);
        if (regular.Kind == BlendSupportKind.Plane)
            return alignment;
        var delta = regular.Origin.OffsetFrom(collapsed.Origin);
        var axialDistance = delta.Cross(collapsed.Axis).Length;
        return axialDistance <= tolerance && (regular.Kind == BlendSupportKind.Sphere || alignment);
    }
}
