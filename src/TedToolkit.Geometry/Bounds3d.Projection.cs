// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts Extent3d::span_along in SolidCore's geom/extent3d.rs.

namespace TedToolkit.Geometry;

public readonly partial record struct Bounds3d
{
    /// <summary>Returns the minimum and maximum corner projections along a direction.</summary>
    /// <param name="origin">The point from which displacements are measured.</param>
    /// <param name="direction">The projection direction. A nonunit direction scales the result by its length.</param>
    /// <returns>The interval of signed projections from the supplied origin.</returns>
    /// <exception cref="ArgumentException">The inputs or computed span exceed the finite coordinate range.</exception>
    public ParameterInterval GetProjectionSpan(Point3d origin, Vector3d direction)
    {
        if (!(Min.IsFinite && Max.IsFinite && origin.IsFinite && direction.IsFinite))
            throw new ArgumentException("The box, reference point, and direction must be finite.");
        var minimum = Min.OffsetFrom(origin);
        var maximum = Max.OffsetFrom(origin);
        var (first, last) = GetProjectionEnds(minimum, maximum, direction);
        if (!(minimum.IsFinite && maximum.IsFinite && double.IsFinite(first) && double.IsFinite(last)))
            throw new ArgumentException("The projection span exceeds the finite range.");
        return new(first, last);
    }

    internal (double Low, double High) GetProjectionEnds(Point3d origin, Vector3d direction) =>
        GetProjectionEnds(Min.OffsetFrom(origin), Max.OffsetFrom(origin), direction);

    private static (double Low, double High) GetProjectionEnds(Vector3d lo, Vector3d hi, Vector3d direction)
    {
        var x = Products(lo.X, hi.X, direction.X);
        var y = Products(lo.Y, hi.Y, direction.Y);
        var z = Products(lo.Z, hi.Z, direction.Z);
        return (x.Min + y.Min + z.Min, x.Max + y.Max + z.Max);

        static (double Min, double Max) Products(double a, double b, double d)
        {
            var first = a * d;
            var second = b * d;
            return (double.MinNumber(first, second), double.MaxNumber(first, second));
        }
    }
}
