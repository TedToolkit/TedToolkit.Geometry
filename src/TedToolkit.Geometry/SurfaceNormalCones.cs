// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts Surface::normal_cone_in_ball in surface/normal_cone.rs.

namespace TedToolkit.Geometry;

/// <summary>A cone that bounds unoriented surface normals.</summary>
/// <param name="Axis">The unit axis of the cone, in either orientation.</param>
/// <param name="HalfAngle">The upper angle in radians from the axis line, less than π/2.</param>
public readonly record struct SurfaceNormalCone3d(Vector3d Axis, double HalfAngle);

/// <summary>Bounds the normal directions of analytic surface supports over spatial balls.</summary>
public static partial class SurfaceNormalCones
{
    private const double UnitRoundoff = 1.1102230246251565e-16;

    /// <summary>Encloses the normal line of the surface at every point inside the ball.</summary>
    /// <param name="surface">The support surface to bound.</param>
    /// <param name="center">The finite model-space center.</param>
    /// <param name="radius">The finite nonnegative ball radius.</param>
    /// <returns>The cone for a plane, sphere, cylinder, cone or ring torus when the angle can be bounded below π/2.</returns>
    /// <remarks>Returns null when a bound is unavailable, including a ball reaching the axis of a radial support,
    /// the center of a sphere, or the apex height of a cone.</remarks>
    /// <exception cref="ArgumentNullException"><paramref name="surface"/> is null.</exception>
    public static SurfaceNormalCone3d? GetNormalConeInBall(this ISurface3d surface, Point3d center, double radius)
    {
        ArgumentNullException.ThrowIfNull(surface);
        var scale = center.OffsetFrom(default).Length;
        if (!(radius >= 0 && double.IsFinite(radius) && double.IsFinite(scale)))
            return null;

        return surface switch
        {
            PlanarSurface3d plane => ForPlane(plane),
            SphereSurface3d sphere => ForSphere(sphere.Frame.Origin, center, scale, radius),
            CylinderSurface3d cylinder => ForAxial(cylinder.Frame, cylinder.Radius, 0, center, scale, radius),
            ConeSurface3d cone => ForAxial(cone.Frame, cone.RadiusAtOrigin, cone.Slope, center, scale, radius),
            TorusSurface3d torus => ForTorus(torus.Frame, torus.MajorRadius, torus.MinorRadius, center, scale, radius),
            ToroidalSurface3d torus => ForTorus(torus.Frame, Math.Abs(torus.MajorRadius), Math.Abs(torus.MinorRadius),
                center, scale, radius),
            _ => null,
        };
    }

    private static SurfaceNormalCone3d? ForPlane(PlanarSurface3d plane)
    {
        if (!plane.TryGetCertifiedNormal(default, out var normal) || !(normal.ErrorBound < 1))
            return null;
        return About(normal.Direction, 2 * Math.Asin(.5 * normal.ErrorBound) + Gamma(8));
    }

    private static SurfaceNormalCone3d? ForSphere(Point3d origin, Point3d center, double scale, double radius)
    {
        var radial = center.OffsetFrom(origin);
        var error = Gamma(16) * (scale + origin.OffsetFrom(default).Length);
        return About(radial, SeenWithin(radius, radial.Length, error));
    }

    private static SurfaceNormalCone3d? ForAxial(Frame3d frame, double atZero, double slope,
        Point3d center, double scale, double radius)
    {
        var axis = frame.ZAxis;
        var offset = center.OffsetFrom(frame.Origin);
        var height = offset.Dot(axis);
        var radial = offset.Subtract(axis.Scale(height));
        var error = Gamma(16) * (scale + frame.Origin.OffsetFrom(default).Length + Math.Abs(atZero));
        if (SeenWithin(radius, radial.Length, error) is not { } aperture)
            return null;
        var signedRadius = atZero + slope * height;
        if (!(Math.Abs(signedRadius) > Math.Abs(slope) * (radius + 2 * error) + error))
            return null;
        return About(radial.Divide(radial.Length).Subtract(axis.Scale(slope * Math.Sign(signedRadius))), aperture);
    }

    private static SurfaceNormalCone3d? ForTorus(Frame3d frame, double major, double minor,
        Point3d center, double scale, double radius)
    {
        if (!(major > minor))
            return null;
        var offset = center.OffsetFrom(frame.Origin);
        var axis = frame.ZAxis;
        var radial = offset.Subtract(axis.Scale(offset.Dot(axis)));
        var length = radial.Length;
        var error = Gamma(16) * (scale + frame.Origin.OffsetFrom(default).Length + major);
        if (SeenWithin(radius, length, error) is not { } azimuth)
            return null;

        // Both the point and the nearest point of the major circle can move inside the ball.
        var fromCircle = offset.Subtract(radial.Scale(major / length));
        var spread = radius + major * azimuth * (1 + Gamma(4));
        return About(fromCircle, SeenWithin(spread, fromCircle.Length, error));
    }

    private static double? SeenWithin(double radius, double length, double error)
    {
        var numerator = radius + 2 * error;
        var denominator = length - error;
        if (!(numerator >= 0 && numerator < denominator && double.IsFinite(denominator)))
            return null;
        var angle = Math.Asin(numerator / denominator) * (1 + Gamma(8)) + Gamma(8);
        return angle < Math.PI / 2 ? angle : null;
    }

    private static SurfaceNormalCone3d? About(Vector3d axis, double? angle) =>
        angle is { } half && axis.TryNormalizeDirection(out var unit) && half < Math.PI / 2
            ? new(unit, half)
            : null;

    internal static ParameterInterval? EncloseOrientedAngles(Vector3d axis, double halfAngle, RoundedVector3d direction)
    {
        var a = new RoundedVector3d(axis);
        var across = a.Cross(direction).ScaledLength();
        var along = a.Dot(direction);
        if (!(across.IsFinite && along.IsFinite && double.IsFinite(halfAngle)))
            return null;

        // atan2(y, x) decreases with x for y >= 0. Its monotonicity in y depends on the sign of x.
        var lo = Math.Atan2(along.High >= 0 ? across.Low : across.High, along.High);
        var hi = Math.Atan2(along.Low >= 0 ? across.High : across.Low, along.Low);
        var roundoff = Gamma(8) * (1 + Math.PI);
        return new(Math.Max(0, Math.BitDecrement(lo - halfAngle - roundoff)),
            Math.Min(Math.PI, Math.BitIncrement(hi + halfAngle + roundoff)));
    }

    private static double Gamma(int operations)
    {
        var rounded = operations * UnitRoundoff;
        return rounded / (1 - rounded);
    }
}
