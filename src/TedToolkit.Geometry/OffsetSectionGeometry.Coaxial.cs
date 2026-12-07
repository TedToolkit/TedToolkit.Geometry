// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the sphere and cone normal sections of offset/offset_executive/reach/quadric.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;
using Vector = TedToolkit.Geometry.RoundedVector3d;

namespace TedToolkit.Geometry;

internal static partial class OffsetSectionGeometry
{
    internal readonly record struct AxialSupport(Frame3d Frame, double Radius, double Slope)
    {
        internal (Interval Radial, Interval Height) Coordinates(Point3d point)
        {
            var axis = new Vector(Frame.ZAxis);
            var from = new Vector(point) - new Vector(Frame.Origin);
            return (Radial(from, axis).ScaledLength(), from.Dot(axis) / axis.ScaledLength());
        }

        internal double Distance(Point3d point, double tolerance)
        {
            var (radial, height) = Coordinates(point);
            var radius = Radius + (Interval)Slope * height;
            var slopeSquared = ((Interval)Slope).Square();
            var normSquared = 1 + slopeSquared;
            var footRadius = (radius + slopeSquared * radial) / normSquared;
            if (!(footRadius.Low > tolerance))
                throw new NotSupportedException("The normal section does not stay on the positive cone nappe.");
            return ((radial - radius) / SqrtNonnegative(normSquared)).Magnitude;
        }
    }

    internal static Meeting MeetCoaxialSphere(Point3d at, AxialSupport wall, SphereSurface3d sphere, double tolerance)
    {
        var (centerGap, centerHeight) = wall.Coordinates(sphere.Frame.Origin);
        var scale = Math.Max(sphere.Radius, Math.Max(sphere.Frame.Origin.MaximumMagnitude, wall.Frame.Origin.MaximumMagnitude));
        if (!(centerGap.High <= Math.Min(tolerance / 16, CertifiedGeometry.Gamma(256) * scale)))
            throw new NotSupportedException("The sphere center is off the cone or cylinder axis.");

        // The sphere becomes a circle and the wall a line in each radial half-plane.
        // Enlarge the circle radius interval by the enclosed roundoff in the center's axial alignment.
        var slope = (Interval)wall.Slope;
        var cos = 1 / SqrtNonnegative(1 + slope.Square());
        var sin = slope * cos;
        var perpendicular = wall.Radius * cos + centerHeight * sin;
        var projection = centerHeight - perpendicular * sin;
        var sphereRadius = (Interval)sphere.Radius + new Interval(-centerGap.High, centerGap.High);
        var discriminant = sphereRadius.Square() - perpendicular.Square();
        if (!(discriminant.Low > 0) || sphere.Radius - perpendicular.Magnitude <= tolerance)
            throw new NotSupportedException("The spherical section has no certified transverse meeting with the wall.");

        var halfChord = SqrtNonnegative(discriminant) * cos;
        var (oldRadius, oldHeight) = wall.Coordinates(at);
        var reach = Math.Min(ReachAt(projection - halfChord), ReachAt(projection + halfChord));
        if (!double.IsFinite(reach))
            throw new NotSupportedException("The spherical section does not meet the positive cone nappe.");
        return new(reach, Crossing: true);

        double ReachAt(Interval station)
        {
            var radius = wall.Radius + slope * station;
            return radius.Low > tolerance ? new Vector(radius - oldRadius, station - oldHeight, 0).ScaledLength().High
                : double.PositiveInfinity;
        }
    }
}
