// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts FacePlane in SolidCore's blend/blend_setback/face_plane.rs.

using System.Diagnostics.CodeAnalysis;
using static TedToolkit.Geometry.BernsteinPolynomial;

namespace TedToolkit.Geometry;

internal enum SetbackFaceKind { Plane, Cylinder, Cone, Sphere }

internal readonly record struct SetbackFacePlane(Frame3d Frame, SetbackFaceKind Kind, double Radius, double Slope)
{
    internal const double DirectionTolerance = 1e-12;

    internal static SetbackFacePlane Create(SetbackFace face, Point3d p, Point3d q)
    {
        var (origin, axis, kind, radius, slope) = face.Surface switch
        {
            PlanarSurface3d plane => (plane.Origin, face.OutwardNormal, SetbackFaceKind.Plane, 0d, 0d),
            CylinderSurface3d cylinder => (cylinder.Frame.Origin, cylinder.Frame.ZAxis, SetbackFaceKind.Cylinder, cylinder.Radius, 0d),
            ConeSurface3d cone => (cone.Frame.Origin, cone.Frame.ZAxis, SetbackFaceKind.Cone, cone.RadiusAtOrigin, cone.Slope),
            SphereSurface3d sphere => (sphere.Frame.Origin, sphere.Frame.ZAxis, SetbackFaceKind.Sphere, sphere.Radius, 0d),
            _ => throw new ArgumentException("The support does not have a setback parameter plane.", nameof(face)),
        };
        axis = Unit(axis);
        var a = p.OffsetFrom(origin);
        var b = q.OffsetFrom(origin);
        Vector3d across;
        if (kind == SetbackFaceKind.Plane)
            across = q.OffsetFrom(p);
        else if (kind == SetbackFaceKind.Sphere)
        {
            var first = Unit(a);
            var second = Unit(b);
            axis = Unit(first.Add(second));
            across = second.Subtract(first);
        }
        else
            across = Unit(a.Subtract(axis.Scale(a.Dot(axis)))).Add(Unit(b.Subtract(axis.Scale(b.Dot(axis)))));
        var x = Unit(across.Subtract(axis.Scale(across.Dot(axis))));
        if (!Frame3d.TryReadOrthonormalAxes(origin, x, axis.Cross(x), out var frame))
            throw new ArithmeticException("The setback parameter plane has no finite frame.");
        return new(frame, kind, radius, slope);

        static Vector3d Unit(Vector3d direction) => direction.Length > DirectionTolerance &&
            direction.TryNormalizeDirection(out var unit) ? unit :
            throw new ArithmeticException("The setback parameter plane has a degenerate direction.");
    }

    internal (Point2d Point, Vector2d Tangent) Project(Point3d point, Vector3d tangent)
    {
        var (x, y, z) = Frame.ToLocal(point);
        var (dx, dy, dz) = Frame.ToLocal(tangent);
        if (Kind == SetbackFaceKind.Plane)
            return (new(x, y), new(dx, dy));
        if (Kind == SetbackFaceKind.Sphere)
        {
            var weight = Radius + z;
            if (!(weight > DirectionTolerance * Radius))
                throw new ArithmeticException("The point lies at the setback chart's stereographic pole.");
            var u = x / weight;
            var v = y / weight;
            return (new(u, v), new((dx - u * dz) / weight, (dy - v * dz) / weight));
        }

        var radius = double.Hypot(x, y);
        var angle = Math.Atan2(y, x);
        if (!(radius > DirectionTolerance && Math.Abs(angle) < Math.PI / 2))
            throw new ArithmeticException("The point lies outside the setback chart's angular half-turn.");
        var t = Math.Tan(.5 * angle);
        var (sine, cosine) = Math.SinCos(angle);
        var angularRate = (cosine * dy - sine * dx) / radius;
        return (new(t, z), new(.5 * (1 + t * t) * angularRate, dz));
    }

    internal bool TryProjectBezier(ReadOnlySpan<HomogeneousPoint3d> controls, [NotNullWhen(true)] out HomogeneousBSplineCurve2d? curve)
    {
        curve = null;
        if (controls.IsEmpty)
            return false;
        var x = new double[controls.Length];
        var y = new double[controls.Length];
        var z = new double[controls.Length];
        var weights = new double[controls.Length];
        var origin = Frame.Origin.OffsetFrom(default);
        for (var i = 0; i < controls.Length; i++)
        {
            var control = controls[i];
            (x[i], y[i], z[i]) = Frame.ToLocal(control.Numerator.Subtract(origin.Scale(control.Weight)));
            weights[i] = control.Weight;
        }

        // Clear the different axial and angular denominators in one Bernstein basis.
        if (Kind == SetbackFaceKind.Sphere)
        {
            for (var i = 0; i < weights.Length; i++)
                weights[i] = Radius * weights[i] + z[i];
        }
        else if (Kind is SetbackFaceKind.Cylinder or SetbackFaceKind.Cone)
        {
            var denominator = new double[weights.Length];
            for (var i = 0; i < weights.Length; i++)
                denominator[i] = Radius * weights[i] + Slope * z[i] + x[i];
            x = Multiply(y, weights);
            y = Multiply(z, denominator);
            weights = Multiply(denominator, weights);
        }

        var result = new HomogeneousPoint2d[weights.Length];
        for (var i = 0; i < result.Length; i++)
        {
            if (!(weights[i] > 0 && double.IsFinite(weights[i]) && double.IsFinite(x[i]) && double.IsFinite(y[i])))
                return false;
            result[i] = new(new(x[i], y[i]), weights[i]);
        }
        curve = new(result.Length - 1, result, UnitKnots(result.Length));
        return true;
    }

    internal (HomogeneousBSplineCurve U, HomogeneousBSplineCurve V) CreateTangentFields(ReadOnlySpan<double> u, ReadOnlySpan<double> v)
    {
        var (x, y, z) = (Frame.XAxis, Frame.YAxis, Frame.ZAxis);
        if (Kind == SetbackFaceKind.Plane)
            return (Bezier([new(x, 0)]), Bezier([new(y, 0)]));
        if (Kind == SetbackFaceKind.Sphere)
            return (SphereField(u, x), SphereField(v, y));

        var square = Multiply(u, u);
        var t = Elevate(u, square.Length - 1);
        var angular = new HomogeneousPoint3d[square.Length];
        var axial = Kind == SetbackFaceKind.Cylinder ? [new HomogeneousPoint3d(z, 0)] : new HomogeneousPoint3d[square.Length];
        for (var i = 0; i < angular.Length; i++)
            angular[i] = new(x.Scale(-2 * t[i]).Add(y.Scale(1 - square[i])), 0);
        if (Kind == SetbackFaceKind.Cone)
            for (var i = 0; i < axial.Length; i++)
                axial[i] = new(x.Scale(Slope * (1 - square[i])).Add(y.Scale(2 * Slope * t[i])).Add(z.Scale(1 + square[i])), 0);
        return (Bezier(angular), Bezier(axial));
    }

    internal static HomogeneousBSplineCurve Bezier(ReadOnlySpan<HomogeneousPoint3d> controls) =>
        new(controls.Length - 1, controls, UnitKnots(controls.Length));

    private HomogeneousBSplineCurve SphereField(ReadOnlySpan<double> coordinates, Vector3d axis)
    {
        var controls = new HomogeneousPoint3d[coordinates.Length];
        var (origin, north) = (Frame.Origin.OffsetFrom(default), Frame.ZAxis);
        for (var i = 0; i < controls.Length; i++)
        {
            var weight = 2 * coordinates[i];
            controls[i] = new(origin.Scale(weight).Add(axis.Scale(2).Subtract(north.Scale(weight)).Scale(Radius)), weight);
        }
        return Bezier(controls);
    }
}
