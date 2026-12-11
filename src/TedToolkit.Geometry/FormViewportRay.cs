// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the display-triangle and visibility queries in solidcore/src/eval/forms_view_queries.rs.

namespace TedToolkit.Geometry;

/// <summary>A precomputed watertight triangle-picking ray for a displayed Form.</summary>
public sealed class FormViewportRay
{
    private readonly Point3d _origin;
    private readonly int _x;
    private readonly int _y;
    private readonly int _z;
    private readonly Vector3d _shear;

    private FormViewportRay(Point3d origin, int x, int y, int z, Vector3d shear)
    {
        _origin = origin;
        _x = x;
        _y = y;
        _z = z;
        _shear = shear;
    }

    /// <summary>Prepares a finite ray with a nonzero direction.</summary>
    public static FormViewportRay? Create(Point3d origin, Vector3d direction)
    {
        if (!origin.IsFinite || !direction.IsFinite || direction == default)
            return null;
        var dx = Math.Abs(direction.X);
        var dy = Math.Abs(direction.Y);
        var dz = Math.Abs(direction.Z);
        var z = dx >= dy && dx >= dz ? 0 : dy >= dz ? 1 : 2;
        var axial = Component(direction, z);
        var x = (z + 1) % 3;
        var y = (z + 2) % 3;
        if (axial < 0)
            (x, y) = (y, x);
        return new(origin, x, y, z, new(Component(direction, x) / axial, Component(direction, y) / axial, 1 / axial));
    }

    /// <summary>Returns the positive ray parameter of a triangle hit when one exists.</summary>
    public double? Hit(Point3d first, Point3d second, Point3d third)
    {
        var a = Frame(first);
        var b = Frame(second);
        var c = Frame(third);
        var u = c.X * b.Y - c.Y * b.X;
        var v = a.X * c.Y - a.Y * c.X;
        var w = b.X * a.Y - b.Y * a.X;
        if ((u < 0 || v < 0 || w < 0) && (u > 0 || v > 0 || w > 0))
            return null;
        var determinant = u + v + w;
        if (determinant == 0)
            return null;
        var t = (u * a.Z + v * b.Z + w * c.Z) / determinant;
        return double.IsFinite(t) && t > 1e-9 ? t : null;
    }

    private Vector3d Frame(Point3d point)
    {
        var offset = point.OffsetFrom(_origin);
        var z = Component(offset, _z);
        return new(Component(offset, _x) - _shear.X * z, Component(offset, _y) - _shear.Y * z, _shear.Z * z);
    }

    private static double Component(Vector3d vector, int axis) => axis switch
    {
        0 => vector.X,
        1 => vector.Y,
        _ => vector.Z,
    };
}

/// <summary>Screen-ray depth and an independent context ray through the exact model point.</summary>
public readonly record struct FormViewportVisibility(double Depth, double Tolerance, Point3d ContextOrigin,
    Vector3d ContextDirection, double ContextDepth)
{
    /// <summary>Tests whether a hit on the point's own preview obscures the point outside its fit tolerance.</summary>
    public bool OwnSurfaceVisible(double? hit) => hit is null || hit.Value >= Depth - Tolerance;
}

public static partial class FormViewportQueries
{
    /// <summary>Builds an exact-point context ray and computes the preview's depth bias.</summary>
    public static FormViewportVisibility? Visibility(Point3d point, Point3d origin, Vector3d direction,
        Point3d nearbyOrigin, double fit, bool perspective)
    {
        var delta = point.OffsetFrom(origin);
        var depth = delta.Dot(direction);
        if (!origin.IsFinite || !direction.IsFinite || !double.IsFinite(depth))
            return null;
        var tolerance = double.MaxNumber(Math.Sqrt(nearbyOrigin.OffsetFrom(origin).LengthSquared), 3 * double.MaxNumber(fit, .05));
        if (!perspective)
            return new(depth, tolerance, point.Along(direction, -depth), direction, depth);
        var length = Math.Sqrt(delta.LengthSquared);
        return double.IsFinite(length) && length > 1e-9
            ? new(depth, tolerance, origin, delta.Divide(length), length) : null;
    }

    /// <summary>Tests whether a context hit precedes the point by more than arithmetic roundoff.</summary>
    public static bool Occludes(Point3d origin, double depth, double hit)
    {
        var scale = double.MaxNumber(origin.MaximumMagnitude, double.MaxNumber(Math.Abs(depth), Math.Abs(hit)));
        return hit < depth - 64 * (double.BitIncrement(1) - 1) * double.MaxNumber(scale, 1);
    }

    /// <summary>Computes squared eye distance for comparing overlapping projected points.</summary>
    public static double DistanceSquared(Point3d point, Point3d eye) => point.OffsetFrom(eye).LengthSquared;
}
