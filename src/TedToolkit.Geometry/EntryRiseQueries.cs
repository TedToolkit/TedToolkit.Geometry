// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the frame, reach, and analytic queries in solidcore/src/geom/entry_rise.rs.

namespace TedToolkit.Geometry;

/// <summary>Geometric queries for the rise of a face above a hole plane.</summary>
public static partial class EntryRiseQueries
{
    /// <summary>Builds the world-to-hole map using the supplied unit normal and transverse X axis.</summary>
    public static Transform3d CreateWorldToHole(Point3d origin, Vector3d normal, Vector3d axisX)
    {
        var y = normal.Cross(axisX);
        return Transform3d.FromRowVectorMatrix(
            [axisX.X, y.X, normal.X, 0, axisX.Y, y.Y, normal.Y, 0, axisX.Z, y.Z, normal.Z, 0,
                -origin.GetSignedProjection(default, axisX), -origin.GetSignedProjection(default, y),
                -origin.GetSignedProjection(default, normal), 1]);
    }

    /// <summary>Determines whether every corner of the supplied box is at or below the axial level.</summary>
    public static bool AreBoxCornersBelow(Bounds3d box, Point3d origin, Vector3d normal, double limit) =>
        box.GetCorners().All(corner => corner.GetSignedProjection(origin, normal) <= limit);

    /// <summary>Tests whether a point may lie in a box widened by the supplied tolerance.</summary>
    /// <remarks>An invalid box or query cannot rule the point out.</remarks>
    public static bool MayBoxContain(Bounds3d box, Point3d point, double tolerance)
    {
        if (!IsFiniteBox(box) || !point.IsFinite || !double.IsFinite(tolerance))
            return true;
        var min = box.Min;
        var max = box.Max;
        return min.X - tolerance <= point.X && point.X <= max.X + tolerance &&
            min.Y - tolerance <= point.Y && point.Y <= max.Y + tolerance &&
            min.Z - tolerance <= point.Z && point.Z <= max.Z + tolerance;
    }

    /// <summary>Gets a point offset by a multiple of the supplied direction.</summary>
    public static Point3d OffsetPoint(Point3d point, Vector3d direction, double distance) => point.Along(direction, distance);

    /// <summary>Gets the unit direction for a finite vector with length greater than 1e-9.</summary>
    public static bool TryGetUnitDirection(Vector3d vector, out Vector3d unit)
    {
        var length = Math.Sqrt(vector.LengthSquared);
        unit = default;
        if (!(length > 1e-9 && double.IsFinite(length)))
            return false;
        unit = vector.Divide(length);
        return true;
    }

    /// <summary>Limits a prism's height to the station of a position plus a nonnegative allowance.</summary>
    public static double LimitPrismHeight(double height, Point3d position, Point3d @base, Vector3d axis, double allowance) =>
        Math.Min(height, position.GetSignedProjection(@base, axis) + Math.Max(0, allowance));

    /// <summary>Gets a plane's maximum rise over the circular reach around the hole axis.</summary>
    /// <returns>The rise, or null when the normal's alignment is 0.1 or less.</returns>
    public static double? GetPlanarRise(Vector3d faceNormal, Vector3d holeNormal, double reach)
    {
        var cosine = faceNormal.Dot(holeNormal);
        if (!(cosine > .1))
            return null;
        var rise = reach * Math.Sqrt(Math.Max(0, 1 - cosine * cosine)) / cosine;
        return double.IsFinite(rise) ? rise : null;
    }

    /// <summary>Gets the planar rise when the position lies on the support within tolerance.</summary>
    public static double? GetPlanarRiseAt(AnalyticSurfaceDefinition.Plane plane, Point3d position, Vector3d holeNormal, double reach, double tolerance)
    {
        ArgumentNullException.ThrowIfNull(plane);
        return Math.Abs(position.GetSignedProjection(plane.Point, plane.Normal)) > tolerance ? null :
            GetPlanarRise(plane.Normal, holeNormal, reach);
    }

    /// <summary>Gets a nonnegative rise limit from the enclosing box and a slack distance.</summary>
    /// <returns>Positive infinity when a finite enclosing box is unavailable.</returns>
    public static double GetMaximumBoxRise(Bounds3d? bounds, Point3d foot, Vector3d normal, double slack)
    {
        if (bounds is not { } box || !IsFiniteBox(box))
            return double.PositiveInfinity;
        var highest = 0d;
        foreach (var corner in box.GetCorners())
        {
            var level = corner.GetSignedProjection(foot, normal);
            if (level > highest)
                highest = level;
        }
        return Math.Max(0, highest + slack);
    }

    /// <summary>Gets the signed station of the foot and the reach widened by its transverse displacement.</summary>
    public static (double AxialOffset, double Radius) GetEffectiveReach(Point3d position, Point3d foot, Vector3d normal, double reach)
    {
        var delta = foot.OffsetFrom(position);
        var axial = delta.Dot(normal);
        return (axial, delta.LengthSquared <= 1e-18 ? reach : reach + delta.Subtract(normal.Scale(axial)).Length);
    }

    /// <summary>Gets the analytic normal at the supplied position in the natural support sense.</summary>
    /// <remarks>Axis and plane directions are supplied as unit vectors.</remarks>
    /// <returns>Null when the position does not define a radial direction.</returns>
    public static Vector3d? GetSurfaceNormal(AnalyticSurfaceDefinition support, Point3d point)
    {
        ArgumentNullException.ThrowIfNull(support);
        return support switch
        {
            AnalyticSurfaceDefinition.Plane plane => plane.Normal,
            AnalyticSurfaceDefinition.Cylinder cylinder => Unit(Transverse(point.OffsetFrom(cylinder.Origin), cylinder.Axis)),
            AnalyticSurfaceDefinition.Cone cone => ConeNormal(cone, point),
            AnalyticSurfaceDefinition.Sphere sphere => Unit(point.OffsetFrom(sphere.Center)),
            AnalyticSurfaceDefinition.Torus torus => Unit(Transverse(point.OffsetFrom(torus.Center), torus.Axis)) is { } radial
                ? Unit(point.OffsetFrom(torus.Center.Along(radial, torus.MajorRadius))) : null,
            _ => null,
        };

        static Vector3d? ConeNormal(AnalyticSurfaceDefinition.Cone cone, Point3d p)
        {
            if (Unit(Transverse(p.OffsetFrom(cone.Apex), cone.Axis)) is not { } outward)
                return null;
            var (sine, cosine) = Math.SinCos(cone.HalfAngleRadians);
            return Unit(outward.Scale(cosine).Subtract(cone.Axis.Scale(sine)));
        }
    }

    /// <summary>Gets the unsigned distance to the analytic support.</summary>
    /// <remarks>The cone distance uses the nappe in the positive axis direction.</remarks>
    public static double GetNearestDistance(AnalyticSurfaceDefinition support, Point3d point)
    {
        ArgumentNullException.ThrowIfNull(support);
        return support switch
        {
            AnalyticSurfaceDefinition.Plane plane => Math.Abs(point.GetSignedProjection(plane.Point, plane.Normal)),
            AnalyticSurfaceDefinition.Cylinder cylinder => Math.Abs(Transverse(point.OffsetFrom(cylinder.Origin), cylinder.Axis).Length - cylinder.Radius),
            AnalyticSurfaceDefinition.Sphere sphere => Math.Abs(point.OffsetFrom(sphere.Center).Length - sphere.Radius),
            AnalyticSurfaceDefinition.Cone cone => ConeDistance(cone, point),
            AnalyticSurfaceDefinition.Torus torus => TorusDistance(torus, point),
            _ => throw new ArgumentException("Unknown analytic support.", nameof(support)),
        };

        static double ConeDistance(AnalyticSurfaceDefinition.Cone cone, Point3d p)
        {
            var v = p.OffsetFrom(cone.Apex);
            var axial = v.Dot(cone.Axis);
            var radial = v.Subtract(cone.Axis.Scale(axial)).Length;
            var (sine, cosine) = Math.SinCos(cone.HalfAngleRadians);
            return axial * cosine + radial * sine <= 0 ? v.Length : Math.Abs(radial * cosine - axial * sine);
        }

        static double TorusDistance(AnalyticSurfaceDefinition.Torus torus, Point3d p)
        {
            var v = p.OffsetFrom(torus.Center);
            var axial = v.Dot(torus.Axis);
            var radius = v.Subtract(torus.Axis.Scale(axial)).Length;
            return Math.Abs(double.Hypot(radius - torus.MajorRadius, axial) - torus.MinorRadius);
        }
    }

    /// <summary>Measures the supported analytic entry rise, with an optional cap from a trimmed face's enclosing box.</summary>
    /// <param name="support">The analytic support.</param>
    /// <param name="faceNormal">The outward unit face normal at the foot.</param>
    /// <param name="position">The hole's reference position.</param>
    /// <param name="foot">The entry witness on the support.</param>
    /// <param name="normal">The unit axis along which rise is measured.</param>
    /// <param name="reach">The hole radius about the reference position.</param>
    /// <param name="bounds">An optional box enclosing the relevant face.</param>
    /// <param name="tolerance">Slack added to the rise cap.</param>
    /// <returns>The nonnegative rise above the reference position.</returns>
    public static double GetAnalyticRise(AnalyticSurfaceDefinition support, Vector3d faceNormal, Point3d position, Point3d foot,
        Vector3d normal, double reach, Bounds3d? bounds = null, double tolerance = 0)
    {
        ArgumentNullException.ThrowIfNull(support);
        if (!(faceNormal.Dot(normal) > .1))
            return 0;
        var (axial, radius) = GetEffectiveReach(position, foot, normal, reach);
        var rise = support switch
        {
            AnalyticSurfaceDefinition.Plane plane => GetPlanarRise(plane.Normal, normal, radius) ?? 0,
            AnalyticSurfaceDefinition.Cylinder cylinder => GetCylinderRise(cylinder, foot, faceNormal, normal, radius),
            AnalyticSurfaceDefinition.Sphere sphere => GetSphereRise(sphere, foot, faceNormal, normal, radius),
            AnalyticSurfaceDefinition.Cone cone => GetConeRise(cone, foot, faceNormal, normal, radius, bounds),
            AnalyticSurfaceDefinition.Torus torus => GetTorusRise(torus, foot, faceNormal, normal, radius),
            _ => 0,
        };
        var total = axial + Math.Min(rise, GetMaximumBoxRise(bounds, foot, normal, tolerance));
        return Nonnegative(total);
    }

    /// <summary>Tests whether the spline control hull can contain a point.</summary>
    /// <remarks>A support without finite positive-weight control bounds cannot exclude the point.</remarks>
    public static bool MaySplineHullContain(ISurface3d surface, Point3d point, double tolerance)
    {
        ArgumentNullException.ThrowIfNull(surface);
        if (surface is BSplineSurface spline)
            return MayBoxContain(spline.GetControlNetBounds(), point, tolerance);
        if (surface is not HomogeneousBSplineSurface projective)
            return true;
        Bounds3d bounds = default;
        foreach (var control in projective.ControlPoints)
        {
            if (!(control.Weight > 0 && double.IsFinite(control.Weight)))
                return true;
            var p = control.Numerator.Divide(control.Weight).AsPoint();
            if (!p.IsFinite)
                return true;
            bounds = bounds.Include(p);
        }
        return MayBoxContain(bounds, point, tolerance);
    }

    /// <summary>Samples a ring around the hole foot in the plane perpendicular to the supplied unit normal.</summary>
    public static Point3d[] SampleRing(Point3d foot, Vector3d normal, double reach, double ring, int count)
    {
        ArgumentOutOfRangeException.ThrowIfNegative(count);
        if (count == 0 || !(reach > 0 && double.IsFinite(reach)))
            return [];
        var (x, y) = GetPlaneAxes(normal);
        var result = new Point3d[count];
        for (var i = 0; i < result.Length; i++)
            result[i] = GetRingPoint(foot, x, y, reach * ring, Math.Tau * i / count);
        return result;
    }

    internal static (Vector3d X, Vector3d Y) GetPlaneAxes(Vector3d normal)
    {
        var (x, y, z) = (Math.Abs(normal.X), Math.Abs(normal.Y), Math.Abs(normal.Z));
        Vector3d other = x <= y && x <= z ? new(1, 0, 0) : y <= z ? new(0, 1, 0) : new(0, 0, 1);
        var first = Unit(normal.Cross(other)) ?? new(1, 0, 0);
        return (first, normal.Cross(first));
    }

    internal static Point3d GetRingPoint(Point3d origin, Vector3d x, Vector3d y, double radius, double theta)
    {
        var (sine, cosine) = Math.SinCos(theta);
        return origin.Along(x.Scale(cosine).Add(y.Scale(sine)), radius);
    }

    internal static double Maximize(double a, double b, int iterations, Func<double, double> evaluate)
    {
        const double inversePhi = .6180339887498949;
        if (a > b)
            (a, b) = (b, a);
        if (Math.Abs(b - a) <= 1e-14)
            return evaluate(.5 * (a + b));
        var c = b - inversePhi * (b - a);
        var d = a + inversePhi * (b - a);
        var (fc, fd) = (evaluate(c), evaluate(d));
        for (var i = 0; i < iterations; i++)
        {
            if (fc < fd)
            {
                (a, c, fc) = (c, d, fd);
                d = a + inversePhi * (b - a);
                fd = evaluate(d);
            }
            else
            {
                (b, d, fd) = (d, c, fc);
                c = b - inversePhi * (b - a);
                fc = evaluate(c);
            }
        }
        return evaluate(.5 * (a + b));
    }

    private static Vector3d Transverse(Vector3d vector, Vector3d axis) => vector.Subtract(axis.Scale(vector.Dot(axis)));
    private static Vector3d? Unit(Vector3d vector) => TryGetUnitDirection(vector, out var unit) ? unit : null;
    private static bool IsFiniteBox(Bounds3d box) => box.IsValid && box.Min.IsFinite && box.Max.IsFinite;
    private static double Nonnegative(double value) => double.IsFinite(value) ? Math.Max(0, value) : 0;
}
