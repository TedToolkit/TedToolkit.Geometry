// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's curve/contact.rs NativeSupport::outside_surface.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public static partial class CurveGapQueries
{
    private static readonly double SurfaceBandRoundoff = 64 * (double.BitIncrement(1) - 1);

    /// <summary>Certifies that a point clears the tolerance band of an analytic surface.</summary>
    /// <param name="point">The finite model-space point.</param>
    /// <param name="surface">A plane, sphere, or cylinder.</param>
    /// <param name="tolerance">The larger of the applicable local and contact tolerances.</param>
    /// <returns>True only when the separation exceeds the tolerance and its rounding allowance.</returns>
    /// <exception cref="ArgumentNullException">The surface is null.</exception>
    public static bool ProvesClearOfSurfaceBand(this Point3d point, ISurface3d surface, double tolerance)
    {
        ArgumentNullException.ThrowIfNull(surface);
        if (!point.IsFinite || !IsSurfaceBandTolerance(tolerance) || !TryReadSurfaceBand(surface, out var band))
            return false;
        var offset = new RoundedVector3d(point) - new RoundedVector3d(band.Origin);
        var residual = band.Kind == SurfaceBandKind.Plane
            ? offset.Dot(band.Axis) : band.Radial(offset).ScaledLength() - band.Radius;
        return IsClear(residual, tolerance, CoordinateScale(point), band);
    }

    /// <summary>Certifies that an entire curve interval clears the tolerance band of an analytic surface.</summary>
    /// <param name="curve">A circular or elliptical curve or, against a plane, a segment or positive-weight spline.</param>
    /// <param name="range">A finite closed interval inside the curve's active domain.</param>
    /// <param name="surface">A plane, sphere, or cylinder.</param>
    /// <param name="tolerance">The larger of the applicable local and contact tolerances.</param>
    /// <returns>True only when the separation can be certified for the entire interval.</returns>
    /// <remarks>Analytic conic proofs use the entire supporting ellipse. Segment and spline proofs use controls restricted to the supplied interval.</remarks>
    /// <exception cref="ArgumentNullException">The curve or surface is null.</exception>
    public static bool ProvesClearOfSurfaceBand(this ICurve3d curve, ParameterInterval range, ISurface3d surface,
        double tolerance)
    {
        ArgumentNullException.ThrowIfNull(curve);
        ArgumentNullException.ThrowIfNull(surface);
        if (!IsActiveRange(curve, range) || !IsSurfaceBandTolerance(tolerance) || !TryReadSurfaceBand(surface, out var band))
            return false;
        if (TryReadSurfaceBandEllipse(curve, out var frame, out var xRadius, out var yRadius))
            return ProvesEllipseClear(frame, xRadius, yRadius, band, tolerance);
        return band.Kind == SurfaceBandKind.Plane && TryReadBandProfile(curve, range, out var nets) &&
            TryProjectBandProfile(nets, band.Origin, band.Axis, out var projection, out var size) &&
            IsClear(projection, tolerance, size, band);
    }

    private static bool ProvesEllipseClear(Frame3d frame, double xRadius, double yRadius, SurfaceBand band, double tolerance)
    {
        var center = new RoundedVector3d(frame.Origin) - new RoundedVector3d(band.Origin);
        var x = new RoundedVector3d(frame.XAxis) * xRadius;
        var y = new RoundedVector3d(frame.YAxis) * yRadius;
        var size = CoordinateScale(frame.Origin) + CoordinateScale(x) + CoordinateScale(y);
        if (band.Kind == SurfaceBandKind.Plane)
            return IsClear(ProjectEllipse(center, x, y, band.Axis), tolerance, size, band);

        center = band.Radial(center);
        x = band.Radial(x);
        y = band.Radial(y);
        var xx = x.LengthSquared();
        var yy = y.LengthSquared();
        var mean = center.LengthSquared() + (xx + yy) * .5;
        // Squared radius has one constant term and two harmonics. Bound each harmonic by its amplitude.
        var first = new RoundedVector3d(center.Dot(x) * 2, center.Dot(y) * 2, default).ScaledLength();
        var second = new RoundedVector3d((xx - yy) * .5, x.Dot(y), default).ScaledLength();
        var variation = (first + second).High;
        var radius = SurfaceBandSquareRoot(mean + new Interval(-variation, variation));
        return IsClear(radius - band.Radius, tolerance, size, band);
    }

    private static Interval ProjectEllipse(RoundedVector3d center, RoundedVector3d x, RoundedVector3d y, RoundedVector3d axis)
    {
        var width = new RoundedVector3d(x.Dot(axis), y.Dot(axis), default).ScaledLength().High;
        return center.Dot(axis) + new Interval(-width, width);
    }

    private static bool TryReadBandProfile(ICurve3d curve, ParameterInterval range, out List<RoundedSplineControl[]> nets)
    {
        nets = [];
        if (curve is not (LineSegment3d or BSplineCurve or HomogeneousBSplineCurve))
            return false;
        try
        {
            return CertifiedCurveSegments.TryReadProfile(curve, range, out nets);
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    private static bool TryProjectBandProfile(List<RoundedSplineControl[]> nets, Point3d origin, RoundedVector3d axis,
        out Interval projection, out double size)
    {
        projection = default;
        size = 0;
        var reference = new RoundedVector3d(origin);
        Interval? range = null;
        foreach (var net in nets)
        foreach (var control in net)
        {
            if (!(control.Weight.Low > 0))
                return false;
            var point = control.Project();
            var projected = (point - reference).Dot(axis);
            if (!point.IsFinite || !projected.IsFinite)
                return false;
            range = range is { } previous ? previous.Hull(projected) : projected;
            size = Math.Max(size, CoordinateScale(point));
        }
        projection = range.GetValueOrDefault();
        return range.HasValue;
    }

    private static bool TryReadSurfaceBand(ISurface3d surface, out SurfaceBand band)
    {
        band = default;
        if (surface is PlanarSurface3d plane)
        {
            if (!TryReadSurfaceBandAxis(plane.AxisU, plane.AxisV, out var axis))
                return false;
            band = new(SurfaceBandKind.Plane, plane.Origin, axis, default);
            return true;
        }

        var (kind, frame, radius) = surface switch
        {
            SphereSurface3d sphere => (SurfaceBandKind.Sphere, sphere.Frame, sphere.Radius),
            CylinderSurface3d cylinder => (SurfaceBandKind.Cylinder, cylinder.Frame, cylinder.Radius),
            _ => (default, default, 0d),
        };
        if (radius == 0 || !frame.Origin.IsFinite || frame.CheckAxes() != FrameAxisIssues.None ||
            !TryReadSurfaceBandAxis(frame.XAxis, frame.YAxis, out var unit))
            return false;
        // The rounded placement axes can perturb the physical radius. The row sums of G − I bound that stretch.
        var x = new RoundedVector3d(frame.XAxis);
        var y = new RoundedVector3d(frame.YAxis);
        var xy = x.Dot(y).Magnitude;
        var errorX = ((x.LengthSquared() - 1).Magnitude + (Interval)xy).High;
        var errorY = ((y.LengthSquared() - 1).Magnitude + (Interval)xy).High;
        var errorZ = 0d;
        if (kind == SurfaceBandKind.Sphere)
        {
            var z = new RoundedVector3d(frame.XAxis.Cross(frame.YAxis));
            var xz = x.Dot(z).Magnitude;
            var yz = y.Dot(z).Magnitude;
            errorX = ((Interval)errorX + xz).High;
            errorY = ((Interval)errorY + yz).High;
            errorZ = ((Interval)(z.LengthSquared() - 1).Magnitude + xz + yz).High;
        }
        var error = Math.Max(errorX, Math.Max(errorY, errorZ));
        var radialRange = SurfaceBandSquareRoot((Interval)1 + new Interval(-error, error)) * radius;
        if (!radialRange.IsFinite)
            return false;
        band = new(kind, frame.Origin, unit, radialRange);
        return true;
    }

    private static bool TryReadSurfaceBandAxis(Vector3d first, Vector3d second, out RoundedVector3d axis)
    {
        axis = default;
        var a = new RoundedVector3d(first) / first.MaximumMagnitude;
        var b = new RoundedVector3d(second) / second.MaximumMagnitude;
        var cross = a.Cross(b);
        var length = cross.ScaledLength();
        if (!length.IsFinite || !(length.Low > 0))
            return false;
        axis = cross / length;
        return axis.IsFinite;
    }

    private static bool TryReadSurfaceBandEllipse(ICurve3d curve, out Frame3d frame, out double xRadius, out double yRadius)
    {
        (frame, xRadius, yRadius) = curve switch
        {
            Circle3d circle => (circle.Frame, circle.Radius, circle.Radius),
            Ellipse3d ellipse => (ellipse.Frame, ellipse.XRadius, ellipse.YRadius),
            CircularArc3d arc => (arc.Circle.Frame, arc.Circle.Radius, arc.Circle.Radius),
            EllipticalArc3d arc => (arc.Ellipse.Frame, arc.Ellipse.XRadius, arc.Ellipse.YRadius),
            _ => (default, 0, 0),
        };
        return xRadius > 0 && yRadius > 0;
    }

    private static bool IsClear(Interval residual, double tolerance, double size, SurfaceBand band)
    {
        var scale = ((Interval)Math.Max(size, CoordinateScale(band.Origin)) + band.Radius.Magnitude).High;
        return IsSeparatedPastReach(residual, tolerance, scale);
    }

    private static bool IsSeparatedPastReach(Interval residual, double tolerance, double scale)
    {
        var reach = ((Interval)scale * SurfaceBandRoundoff + tolerance).High;
        return residual.IsFinite && double.IsFinite(reach) && (residual.Low > reach || residual.High < -reach);
    }

    private static bool IsSurfaceBandTolerance(double tolerance) => tolerance >= 0 && double.IsFinite(tolerance);

    private static Interval SurfaceBandSquareRoot(Interval value) =>
        value.IsFinite && value.High >= 0
            ? new(Math.Max(0, Math.BitDecrement(Math.Sqrt(Math.Max(0, value.Low)))), Math.BitIncrement(Math.Sqrt(value.High)))
            : Interval.Whole;

    private static double CoordinateScale(Point3d point) => point.OffsetFrom(default).MaximumMagnitude;

    private static double CoordinateScale(RoundedVector3d point) =>
        Math.Max(point.X.Magnitude, Math.Max(point.Y.Magnitude, point.Z.Magnitude));

    private enum SurfaceBandKind { Plane, Sphere, Cylinder }

    private readonly record struct SurfaceBand(SurfaceBandKind Kind, Point3d Origin, RoundedVector3d Axis, Interval Radius)
    {
        internal RoundedVector3d Radial(RoundedVector3d vector) =>
            Kind == SurfaceBandKind.Cylinder ? vector - Axis * vector.Dot(Axis) : vector;
    }
}
