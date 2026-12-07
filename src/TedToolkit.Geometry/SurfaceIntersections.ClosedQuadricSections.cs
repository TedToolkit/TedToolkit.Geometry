// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts ssi/src/quadric.rs's sphere and definite plane-quadric sections.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private const double QuadricMachineEpsilon = 2.220446049250313e-16;

    private static bool TryTraceClosedQuadricPair(PreparedSplineIntersectionPatch first, PreparedSplineIntersectionPatch second,
        double tolerance, SplinePatchSearchState? state, CancellationToken cancellationToken,
        [NotNullWhen(true)] out SplineTraceIntersection? intersection)
    {
        intersection = null;
        var planeFirst = first.AnalyticSupport is PlanarSurface3d;
        var (planeChart, other) = planeFirst ? (first, second) : (second, first);
        if (planeChart.AnalyticSupport is not PlanarSurface3d plane ||
            !AnalyticImplicitSupport.TryRead(plane, out var support))
            return false;

        var basis = support.Frame;
        SplineAlgebraicForm? form = null;
        ClosedQuadricSection section;
        if (other.AnalyticSupport is SphereSurface3d sphere)
        {
            if (!TrySolvePlaneSphere(basis, sphere, tolerance, out section))
                return false;
        }
        else
        {
            if (other.AnalyticSupport is not null || Math.Max(other.Surface.DegreeU, other.Surface.DegreeV) != 2 ||
                !other.TryFitAlgebraicSupport(out form, 2, cancellationToken) ||
                !form.TryReadQuadraticPart(out var quadratic) ||
                !TrySolvePlaneQuadric(basis, form, quadratic, tolerance, out section))
                return false;
        }

        try
        {
            return new QuadricSectionClipper(planeChart, other, plane, planeFirst, tolerance, cancellationToken)
                .TryClip(section, form, state, out intersection);
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    private enum ClosedQuadricKind { Apart, Touch, Ellipse }

    private readonly record struct ClosedQuadricSection(ClosedQuadricKind Kind, Point3d Point, Ellipse3d Ellipse)
    {
        public static ClosedQuadricSection Touch(Point3d point) => new(ClosedQuadricKind.Touch, point, default);
    }

    private static bool TrySolvePlaneSphere(Frame3d plane, SphereSurface3d sphere, double tolerance,
        out ClosedQuadricSection section)
    {
        section = default;
        var sphereCenter = sphere.Frame.Origin;
        var distance = CompensatedPlaneDistance(sphereCenter, plane.Origin, plane.ZAxis);
        if (!double.IsFinite(distance))
            return false;
        var absolute = Math.Abs(distance);
        var gap = sphere.Radius - absolute;
        var band = (4 * QuadricMachineEpsilon) * Math.Max(sphere.Radius, absolute);
        if (gap < -Math.Max(tolerance, band))
            return true;

        var center = sphereCenter.Along(plane.ZAxis, -distance);
        if (!center.IsFinite)
            return false;
        if (gap <= band)
        {
            var onSphere = sphereCenter.Along(plane.ZAxis, -Math.CopySign(sphere.Radius, distance));
            if (!onSphere.IsFinite)
                return false;
            section = ClosedQuadricSection.Touch(center.Midpoint(onSphere));
            return true;
        }
        var radius = CircularLineIntersection.HalfChordLength(sphere.Radius, absolute);
        return TryCreateQuadricEllipse(plane, center, plane.XAxis, radius, radius, out section);
    }

    private static bool TrySolvePlaneQuadric(Frame3d plane, SplineAlgebraicForm form, QuadraticSplineForm quadratic,
        double tolerance, out ClosedQuadricSection section)
    {
        section = default;
        var a = plane.XAxis;
        var b = plane.YAxis;
        var ma = quadratic.Multiply(a);
        var mb = quadratic.Multiply(b);
        var p0 = plane.Origin.OffsetFrom(form.Center).Divide(form.LengthScale);
        var linear = quadratic.Multiply(p0).Add(quadratic.LinearHalf);
        var xx = a.Dot(ma);
        var xy = a.Dot(mb);
        var yy = b.Dot(mb);
        var scale = Math.Max(Math.Abs(xx), Math.Max(Math.Abs(xy), Math.Abs(yy)));
        if (!(scale > 0 && double.IsFinite(scale)))
            return false;

        // The pullback's normalized determinant distinguishes definite sections from open conics.
        var sign = Math.CopySign(1, xx);
        xx = sign * xx / scale;
        xy = sign * xy / scale;
        yy = sign * yy / scale;
        var det = Math.FusedMultiplyAdd(xx, yy, -xy * xy);
        if (!(det > 1e-12))
            return false;

        var lx = sign * a.Dot(linear) / scale;
        var ly = sign * b.Dot(linear) / scale;
        var s = (xy * ly - yy * lx) / det;
        var t = (xy * lx - xx * ly) / det;
        var center = plane.Origin.Along(a.Scale(s).Add(b.Scale(t)), form.LengthScale);
        if (!center.IsFinite)
            return false;
        var (value, gradient, terms) = form.Evaluate(center);
        if (!(double.IsFinite(value) && double.IsFinite(terms)))
            return false;

        value *= sign;
        var band = (16 * QuadricMachineEpsilon + form.MaximumRelativeResidual) * terms;
        if (value > band)
        {
            var length = gradient.Length;
            if (length > 0 && value / length <= tolerance)
                section = ClosedQuadricSection.Touch(center);
            return true;
        }
        if (value >= -band)
        {
            section = ClosedQuadricSection.Touch(form.TryProjectPoint(center, out var foot) ? center.Midpoint(foot) : center);
            return true;
        }

        var lambda1 = .5 * (xx + yy) + double.Hypot(.5 * (xx - yy), xy);
        var lambda2 = det / lambda1;
        var angle = .5 * Math.Atan2(2 * xy, xx - yy);
        var (sin, cos) = Math.SinCos(angle);
        var x = a.Scale(cos).Add(b.Scale(sin));
        var level = -value / scale;
        return TryCreateQuadricEllipse(plane, center, x,
            form.LengthScale * Math.Sqrt(level / lambda1), form.LengthScale * Math.Sqrt(level / lambda2), out section);
    }

    private static bool TryCreateQuadricEllipse(Frame3d plane, Point3d center, Vector3d axisX,
        double radiusX, double radiusY, out ClosedQuadricSection section)
    {
        section = default;
        if (!(radiusX > 0 && radiusY > 0 && double.IsFinite(radiusX) && double.IsFinite(radiusY)) ||
            !Frame3d.TryCreateFromStep(center, plane.ZAxis, axisX, out var frame))
            return false;
        section = new(ClosedQuadricKind.Ellipse, default, new(frame, radiusX, radiusY));
        return true;
    }

    private static double CompensatedPlaneDistance(Point3d point, Point3d origin, Vector3d normal)
    {
        var (x, dx) = TwoSum(point.X, -origin.X);
        var (y, dy) = TwoSum(point.Y, -origin.Y);
        var (z, dz) = TwoSum(point.Z, -origin.Z);
        double sum = 0, error = 0;
        Add(x, normal.X);
        Add(y, normal.Y);
        Add(z, normal.Z);
        Add(dx, normal.X);
        Add(dy, normal.Y);
        Add(dz, normal.Z);
        return sum + error;

        void Add(double coordinate, double axis)
        {
            var product = coordinate * axis;
            var (total, correction) = TwoSum(sum, product);
            sum = total;
            error += correction + Math.FusedMultiplyAdd(coordinate, axis, -product);
        }

        static (double Sum, double Error) TwoSum(double a, double b)
        {
            var sum = a + b;
            var right = sum - a;
            return (sum, a - (sum - right) + (b - right));
        }
    }
}
