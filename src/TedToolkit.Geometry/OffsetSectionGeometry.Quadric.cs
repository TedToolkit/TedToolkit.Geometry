// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the implicit equations and positive-nappe checks in offset/offset_executive/reach/quadric.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;
using Vector = TedToolkit.Geometry.RoundedVector3d;

namespace TedToolkit.Geometry;

internal static partial class OffsetSectionGeometry
{
    internal readonly record struct Quadric(AnalyticImplicitKind Kind, Point3d Origin, Vector3d Direction, double Radius = 0, double Slope = 0)
    {
        internal Quadric(Plane3d plane) : this(AnalyticImplicitKind.Plane, plane.Origin, plane.Normal) { }
        internal Quadric(SphereSurface3d sphere) : this(AnalyticImplicitKind.Sphere, sphere.Frame.Origin, default, sphere.Radius) { }
        internal Quadric(AxialSupport wall) : this(wall.Slope == 0 ? AnalyticImplicitKind.Cylinder : AnalyticImplicitKind.Cone,
            wall.Frame.Origin, wall.Frame.ZAxis, wall.Radius, wall.Slope) { }

        internal Vector UnitAxis
        {
            get
            {
                var axis = new Vector(Direction);
                return Kind == AnalyticImplicitKind.Sphere ? default : axis / axis.ScaledLength();
            }
        }

        internal Interval Distance(Vector point) => Absolute(SignedDistance(point, default, out _));

        internal Interval SignedDistance(Vector point, Vector velocity, out Interval rate)
        {
            var relative = point - new Vector(Origin);
            if (Kind == AnalyticImplicitKind.Sphere)
            {
                var length = relative.ScaledLength();
                rate = relative.Dot(velocity) / length;
                return length - Radius;
            }
            var axis = UnitAxis;
            var height = relative.Dot(axis);
            var heightRate = velocity.Dot(axis);
            if (Kind == AnalyticImplicitKind.Plane)
            {
                rate = heightRate;
                return height;
            }
            var radialOffset = relative - axis * height;
            var radial = radialOffset.ScaledLength();
            var radius = Radius + Slope * height;
            var squared = ((Interval)Slope).Square();
            if (!((radius + squared * radial).Low > 0))
            {
                rate = new(double.NegativeInfinity, double.PositiveInfinity);
                return rate;
            }
            var lineScale = SqrtNonnegative(1 + squared);
            rate = (radialOffset.Dot(velocity - axis * heightRate) / radial - Slope * heightRate) / lineScale;
            return (radial - radius) / lineScale;
        }

        internal (Interval Value, Vector Gradient, bool ValidNappe) Evaluate(Vector relative, Vector axis, double scale)
        {
            var radius = ((Interval)Radius).TightDivide(scale);
            if (Kind == AnalyticImplicitKind.Sphere)
                return (relative.LengthSquared() - radius.Square(), relative * 2, true);
            var height = relative.Dot(axis);
            if (Kind == AnalyticImplicitKind.Plane)
                return (height, axis, true);
            var radial = relative - axis * height;
            radius += Slope * height;
            return (radial.LengthSquared() - radius.Square(), (radial - axis * (Slope * radius)) * 2, radius.Low > 0);
        }

        internal static Interval Absolute(Interval interval) => interval.Low >= 0 ? interval : interval.High <= 0
            ? new(-interval.High, -interval.Low) : new(0, interval.Magnitude);
    }
}
