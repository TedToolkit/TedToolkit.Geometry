// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the analytic foot construction in ssi/src/surface3.rs.

namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    /// <summary>Finds a closest point on an untrimmed analytic support.</summary>
    /// <param name="support">A plane, sphere, cylinder, cone or toroidal surface.</param>
    /// <param name="point">The finite spatial point to project.</param>
    /// <param name="foot">A closest point on the support on success.</param>
    /// <returns>True if the support is analytic and the projection is representable.</returns>
    /// <remarks>
    /// A cone uses the nappe with nonnegative radius. When the closest point is nonunique,
    /// a direction from the support's frame selects one of the closest points.
    /// </remarks>
    /// <exception cref="ArgumentNullException">The support is null.</exception>
    /// <exception cref="ArgumentException">The spatial point is nonfinite.</exception>
    public static bool TryGetImplicitSurfaceFoot(ISurface3d support, Point3d point, out Point3d foot)
    {
        ArgumentNullException.ThrowIfNull(support);
        if (!point.IsFinite)
            throw new ArgumentException("The point must be finite.", nameof(point));
        foot = default;
        if (!AnalyticImplicitSupport.TryRead(support, out var equation))
            return false;
        var frame = equation.Frame;
        var offset = point.OffsetFrom(frame.Origin);
        if (!offset.IsFinite)
            return false;

        var axis = frame.ZAxis;
        var height = offset.Dot(axis);
        Point3d projected;
        switch (equation.Kind)
        {
            case AnalyticImplicitKind.Plane:
                projected = point.Along(axis, -height);
                break;
            case AnalyticImplicitKind.Sphere:
                projected = frame.Origin.Along(Direction(offset, frame.XAxis), equation.Radius);
                break;
            default:
                var (x, y) = (offset.Dot(frame.XAxis), offset.Dot(frame.YAxis));
                var radius = double.Hypot(x, y);
                var radial = Direction(frame.XAxis.Scale(x).Add(frame.YAxis.Scale(y)), frame.XAxis);
                if (!double.IsFinite(height) || !double.IsFinite(radius))
                    return false;
                projected = equation.Kind switch
                {
                    AnalyticImplicitKind.Cylinder => frame.Origin.Along(axis, height).Along(radial, equation.Radius),
                    AnalyticImplicitKind.Cone => ConeFoot(),
                    AnalyticImplicitKind.Torus => TorusFoot(),
                    _ => throw new InvalidOperationException("Unknown analytic surface equation."),
                };
                break;

                Point3d ConeFoot()
                {
                    var (sine, cosine) = Math.SinCos(Math.Abs(equation.Angle));
                    var apexHeight = -equation.Radius / equation.Slope;
                    var orientation = Math.Sign(equation.Angle);
                    var along = Math.Max(0, radius * sine + orientation * (height - apexHeight) * cosine);
                    return frame.Origin.Along(axis, apexHeight + orientation * along * cosine).Along(radial, along * sine);
                }

                Point3d TorusFoot()
                {
                    var center = equation.Radius;
                    var minor = equation.MinorRadius;
                    var near = double.Hypot(radius - center, height);
                    var far = double.Hypot(radius + center, height);
                    // A spindle can have a nearer point on the other meridian.
                    if (Math.Abs(far - minor) < Math.Abs(near - minor))
                        center = -center;
                    var section = new Vector3d(radius - center, height, 0);
                    var unit = Direction(section, new(1, 0, 0));
                    return frame.Origin.Along(radial, center + minor * unit.X).Along(axis, minor * unit.Y);
                }
        }
        if (!projected.IsFinite)
            return false;
        foot = projected;
        return true;

        static Vector3d Direction(Vector3d value, Vector3d fallback) =>
            value.TryNormalizeDirection(out var result) ? result : fallback;
    }
}
