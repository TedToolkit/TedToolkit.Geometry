// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts query/same_surface.rs in SolidCore.

namespace TedToolkit.Geometry;

/// <summary>An untrimmed analytic support described by its geometric parameters.</summary>
/// <remarks>Direction lengths are ignored. The comparison validates the stored parameters.</remarks>
public abstract record AnalyticSurfaceDefinition
{
    private AnalyticSurfaceDefinition() { }

    /// <summary>A plane through a point, with either sense of its normal.</summary>
    /// <param name="Point">A point on the plane.</param>
    /// <param name="Normal">The plane normal.</param>
    public sealed record Plane(Point3d Point, Vector3d Normal) : AnalyticSurfaceDefinition;

    /// <summary>A cylinder around a line.</summary>
    /// <param name="Origin">A point on the axis.</param>
    /// <param name="Axis">The direction of the axis.</param>
    /// <param name="Radius">The cylinder radius.</param>
    public sealed record Cylinder(Point3d Origin, Vector3d Axis, double Radius) : AnalyticSurfaceDefinition;

    /// <summary>A cone described at its apex.</summary>
    /// <param name="Apex">The cone apex.</param>
    /// <param name="Axis">The direction of the cone axis.</param>
    /// <param name="HalfAngleRadians">The half angle, strictly between −π/2 and π/2.</param>
    public sealed record Cone(Point3d Apex, Vector3d Axis, double HalfAngleRadians) : AnalyticSurfaceDefinition;

    /// <summary>A sphere described by its center and radius.</summary>
    /// <param name="Center">The center of the sphere.</param>
    /// <param name="Radius">The sphere radius.</param>
    public sealed record Sphere(Point3d Center, double Radius) : AnalyticSurfaceDefinition;

    /// <summary>A torus described by its central circle and tube radius.</summary>
    /// <param name="Center">The center of the central circle.</param>
    /// <param name="Axis">The axis perpendicular to the plane of the central circle.</param>
    /// <param name="MajorRadius">The central circle's radius.</param>
    /// <param name="MinorRadius">The tube radius.</param>
    public sealed record Torus(Point3d Center, Vector3d Axis, double MajorRadius, double MinorRadius) : AnalyticSurfaceDefinition;
}

public static partial class AnalyticSurfaceComparison
{
    /// <summary>Tests whether two analytic definitions describe one support within tolerance over a box.</summary>
    /// <param name="first">The first support's geometric parameters.</param>
    /// <param name="second">The second support's geometric parameters.</param>
    /// <param name="region">The finite ordered comparison box with positive diagonal length.</param>
    /// <param name="tolerance">The finite nonnegative distance tolerance in model units.</param>
    /// <returns>True for equal parameters or when the geometric parameters agree within the box-dependent tolerances.</returns>
    /// <remarks>Plane gaps are bounded at the box corners with a rounding allowance. Cylinders and cones share an axis
    /// comparison centered on the box and both nappes of a cone qualify. A torus whose major radius magnitude is within
    /// tolerance of zero is compared as a sphere. The comparison uses the definitions directly, without subdivision.</remarks>
    /// <exception cref="ArgumentNullException">A definition is null.</exception>
    /// <exception cref="ArgumentException">A coordinate or dimension is nonfinite, a direction is zero, or a cone angle is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The box or tolerance is invalid.</exception>
    public static bool AreSameSurface(AnalyticSurfaceDefinition first, AnalyticSurfaceDefinition second,
        Bounds3d region, double tolerance)
    {
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(second);
        if (!(tolerance >= 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        var reach = Math.Sqrt(region.Size.LengthSquared);
        if (!region.IsValid || !region.Min.IsFinite || !region.Max.IsFinite || !(reach > 0 && double.IsFinite(reach)))
            throw new ArgumentOutOfRangeException(nameof(region), "A finite ordered box with positive diagonal length is required.");

        var a = Normalize(first, tolerance, nameof(first));
        var b = Normalize(second, tolerance, nameof(second));
        if (first == second)
            return true;

        switch ((a, b))
        {
            case (AnalyticSurfaceDefinition.Plane left, AnalyticSurfaceDefinition.Plane right):
                var corners = region.GetCorners();
                return PlaneWithin(left, right, corners, tolerance) && PlaneWithin(right, left, corners, tolerance);
            case (AnalyticSurfaceDefinition.Cylinder or AnalyticSurfaceDefinition.Cone,
                AnalyticSurfaceDefinition.Cylinder or AnalyticSurfaceDefinition.Cone):
                return ConesMatch(Recenter(ToCone(a), region.Midpoint), Recenter(ToCone(b), region.Midpoint), region, tolerance);
            case (AnalyticSurfaceDefinition.Sphere left, AnalyticSurfaceDefinition.Sphere right):
                return SpheresMatch((left.Center, left.Radius), (right.Center, right.Radius), tolerance);
            case (AnalyticSurfaceDefinition.Torus left, AnalyticSurfaceDefinition.Torus right):
                if (!SpheresMatch((left.Center, left.MajorRadius), (right.Center, right.MajorRadius), tolerance) ||
                    Math.Abs(left.MinorRadius - right.MinorRadius) > tolerance)
                    return false;
                var far = 0d;
                foreach (var corner in region.GetCorners())
                    far = Math.Max(far, Math.Max(corner.OffsetFrom(left.Center).Length, corner.OffsetFrom(right.Center).Length));
                return ReadAxisPlacement(left.Center, left.Axis).IsCoaxialWith(ReadAxisPlacement(right.Center, right.Axis), tolerance, far);
            default:
                return false;
        }
    }

    private static bool PlaneWithin(AnalyticSurfaceDefinition.Plane from, AnalyticSurfaceDefinition.Plane on,
        IReadOnlyList<Point3d> corners, double tolerance)
    {
        var cosine = on.Normal.Dot(from.Normal);
        foreach (var corner in corners)
        {
            var p = corner.OffsetFrom(from.Point);
            var q = corner.OffsetFrom(on.Point);
            var gap = Math.Abs(p.Dot(from.Normal) - q.Dot(on.Normal) * cosine);
            var rounding = CertifiedGeometry.Gamma(27) * (p.Length + q.Length);
            if (!(gap + rounding <= tolerance))
                return false;
        }
        return true;
    }

    private static ConeDefinition Recenter(ConeDefinition cone, Point3d middle)
    {
        var axis = cone.Frame.ZAxis;
        var along = middle.OffsetFrom(cone.Frame.Origin).Dot(axis);
        return new(cone.Frame.Translate(axis.Scale(along)), cone.Radius + cone.Slope * along, cone.Slope);
    }

    private static AnalyticSurfaceDefinition Normalize(AnalyticSurfaceDefinition definition, double tolerance, string name)
    {
        switch (definition)
        {
            case AnalyticSurfaceDefinition.Plane p:
                return new AnalyticSurfaceDefinition.Plane(Point(p.Point), Unit(p.Normal));
            case AnalyticSurfaceDefinition.Cylinder c:
                return new AnalyticSurfaceDefinition.Cylinder(Point(c.Origin), Unit(c.Axis), Number(c.Radius));
            case AnalyticSurfaceDefinition.Cone c when Math.Abs(c.HalfAngleRadians) < Math.PI / 2:
                return new AnalyticSurfaceDefinition.Cone(Point(c.Apex), Unit(c.Axis), c.HalfAngleRadians);
            case AnalyticSurfaceDefinition.Cone:
                throw new ArgumentException("The cone half angle must be within (−π/2, π/2).", name);
            case AnalyticSurfaceDefinition.Sphere s:
                return new AnalyticSurfaceDefinition.Sphere(Point(s.Center), Number(s.Radius));
            case AnalyticSurfaceDefinition.Torus t:
                var major = Number(t.MajorRadius);
                var minor = Number(t.MinorRadius);
                var center = Point(t.Center);
                var axis = Unit(t.Axis);
                return Math.Abs(major) <= tolerance ? new AnalyticSurfaceDefinition.Sphere(center, minor) :
                    new AnalyticSurfaceDefinition.Torus(center, axis, major, minor);
            default:
                throw new ArgumentException("The analytic definition is unsupported.", name);
        }

        Point3d Point(Point3d p) => p.IsFinite ? p : throw new ArgumentException("The support point must be finite.", name);
        double Number(double value) => double.IsFinite(value) ? value : throw new ArgumentException("The radius must be finite.", name);
        Vector3d Unit(Vector3d direction) => direction.TryNormalizeDirection(out var unit) ? unit :
            throw new ArgumentException("The support direction must be finite and nonzero.", name);
    }

    private static ConeDefinition ToCone(AnalyticSurfaceDefinition definition) => definition switch
    {
        AnalyticSurfaceDefinition.Cone cone => new(ReadAxisPlacement(cone.Apex, cone.Axis), 0, Math.Tan(cone.HalfAngleRadians)),
        AnalyticSurfaceDefinition.Cylinder cylinder => new(ReadAxisPlacement(cylinder.Origin, cylinder.Axis), cylinder.Radius, 0),
        _ => throw new InvalidOperationException("The comparison requires a cone or cylinder."),
    };

    private static Frame3d ReadAxisPlacement(Point3d origin, Vector3d axis)
    {
        if (Frame3d.TryCreateAxes(axis, null, out _, out var x, out var y) &&
            Frame3d.TryReadOrthonormalAxes(origin, x, y, out var frame))
            return frame;
        throw new ArithmeticException("The support axis could not be represented by a placement.");
    }
}
