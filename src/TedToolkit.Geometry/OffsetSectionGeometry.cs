// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts offset/offset_executive/reach.rs and reach/quadric.rs::Radical.

using Interval = TedToolkit.Geometry.RoundedInterval;
using Vector = TedToolkit.Geometry.RoundedVector3d;

namespace TedToolkit.Geometry;

internal static partial class OffsetSectionGeometry
{
    internal readonly record struct Plane(Vector Origin, Vector Normal)
    {
        internal Plane(Plane3d plane) : this(new Vector(plane.Origin), new Vector(plane.Normal)) { }
        internal Plane(Point3d point, Vector3d normal) : this(new Vector(point), new Vector(normal)) { }
        internal Interval Height(Vector from) => (Origin - from).Dot(Normal);
    }

    internal readonly record struct Meeting(double Reach, bool Apart = false, bool Crossing = false);

    internal static double PlaneDistance(Point3d at, Plane plane) =>
        (plane.Height(new Vector(at)) / plane.Normal.ScaledLength()).Magnitude;

    internal static double LineDistance(Point3d at, Plane a, Plane b) => Foot(new Vector(at), a, b).ScaledLength().High;

    internal static double CornerDistance(Point3d at, Plane a, Plane b, Plane c)
    {
        var query = new Vector(at);
        var cross = b.Normal.Cross(c.Normal);
        var shift = cross * a.Height(query) + c.Normal.Cross(a.Normal) * b.Height(query) + a.Normal.Cross(b.Normal) * c.Height(query);
        return (shift / a.Normal.Dot(cross)).ScaledLength().High;
    }

    internal static Interval CylinderDistance(Point3d at, CylinderSurface3d cylinder) =>
        Radial(new Vector(at) - new Vector(cylinder.Frame.Origin), new Vector(cylinder.Frame.ZAxis)).ScaledLength() - cylinder.Radius;

    internal static Plane? ReadRadicalPlane(CylinderSurface3d a, CylinderSurface3d b)
    {
        if (a.Frame.ZAxis != b.Frame.ZAxis && a.Frame.ZAxis != b.Frame.ZAxis.Scale(-1))
            throw new NotSupportedException("The cylinder axes must have the same direction for a closed-form section.");
        if (a.Frame.Origin == b.Frame.Origin)
            return null;
        var first = new Vector(a.Frame.Origin);
        var axis = new Vector(a.Frame.ZAxis);
        var offset = new Vector(b.Frame.Origin) - first;
        var radial = Radial(offset, axis);
        var length = radial.ScaledLength();
        if (!(length.Low > 0))
        {
            if (length.High <= CertifiedGeometry.Gamma(32) * offset.ScaledLength().High)
                return null;
            throw new NotSupportedException("The radial separation of the cylinder axes could not be resolved.");
        }
        var height = (((Interval)a.Radius).Square() - ((Interval)b.Radius).Square() + radial.LengthSquared()) / 2;
        return new(first + radial * (height / radial.LengthSquared()), radial);
    }

    internal static Meeting MeetCylinder(Point3d at, Plane a, Plane b, CylinderSurface3d cylinder, double tolerance)
    {
        var query = new Vector(at);
        var shift = Foot(query, a, b);
        var tangent = a.Normal.Cross(b.Normal);
        var axis = new Vector(cylinder.Frame.ZAxis);
        var radialDirection = Radial(tangent, axis);
        var radialOrigin = Radial(query - new Vector(cylinder.Frame.Origin) + shift, axis);
        var squaredSpeed = radialDirection.LengthSquared();
        if (!(squaredSpeed.Low > 0))
            throw new NotSupportedException("The normal section does not cross the cylinder's axis direction.");

        var radialFoot = (default(Interval) - radialDirection.Dot(radialOrigin)) / squaredSpeed;
        var fromAxis = radialOrigin + radialDirection * radialFoot;
        var gap = fromAxis.ScaledLength() - cylinder.Radius;
        if (gap.Low > tolerance)
            return new(0, Apart: true);
        var discriminant = ((Interval)cylinder.Radius).Square() - fromAxis.LengthSquared();
        if (discriminant.High < 0 && gap.High > tolerance)
            throw new NotSupportedException("The section's narrow gap could not be resolved.");

        var root = SqrtNonnegative(discriminant / squaredSpeed);
        // The sign of the root selects the nearer meeting. The smaller upper bound still encloses it.
        var near = Math.Min((shift + tangent * (radialFoot - root)).ScaledLength().High,
            (shift + tangent * (radialFoot + root)).ScaledLength().High);
        return new(near, Crossing: discriminant.Low > 0);
    }

    private static Vector Foot(Vector from, Plane a, Plane b)
    {
        var aa = a.Normal.LengthSquared();
        var bb = b.Normal.LengthSquared();
        var cross = a.Normal.Dot(b.Normal);
        var determinant = a.Normal.Cross(b.Normal).LengthSquared();
        var (ha, hb) = (a.Height(from), b.Height(from));
        return (a.Normal * (bb * ha - cross * hb) + b.Normal * (aa * hb - cross * ha)) / determinant;
    }

    private static Vector Radial(Vector displacement, Vector axis) =>
        displacement - axis * (displacement.Dot(axis) / axis.LengthSquared());

    private static Interval SqrtNonnegative(Interval interval) => new(
        interval.Low > 0 ? Math.BitDecrement(Math.Sqrt(interval.Low)) : 0,
        interval.High > 0 ? Math.BitIncrement(Math.Sqrt(interval.High)) : 0);
}
