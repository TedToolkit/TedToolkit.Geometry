// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts SmApiCreateRectangle and SmApiCreateRegularPolygon, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public static partial class PlanarGeometry
{
    private const double OutlineCoordinateLimit = 1e18;

    /// <summary>Creates a rectangle in a plane parallel to world XY, starting at its lower-left corner and winding counterclockwise.</summary>
    /// <param name="center">The rectangle's center.</param>
    /// <param name="length">The positive extent along the X axis.</param>
    /// <param name="width">The positive extent along the Y axis.</param>
    /// <param name="edges">The four ordered edges on success or an empty array on failure.</param>
    /// <returns>False if a size is nonpositive, a corner exceeds the native coordinate range, or an edge collapses.</returns>
    public static bool TryCreateRectangle(Point3d center, double length, double width, out LineSegment3d[] edges)
    {
        edges = [];
        if (!(length > 0 && width > 0))
            return false;

        var halfLength = length * .5;
        var halfWidth = width * .5;
        var left = center.X - halfLength;
        var right = center.X + halfLength;
        var bottom = center.Y - halfWidth;
        var top = center.Y + halfWidth;
        var z = center.Z;
        if (!HasOutlineBounds(left, right, bottom, top, z) ||
            !LineSegment3d.TryCreate(new(left, bottom, z), new(right, bottom, z), out var lower) ||
            !LineSegment3d.TryCreate(lower.End, new(right, top, z), out var eastern) ||
            !LineSegment3d.TryCreate(eastern.End, new(left, top, z), out var upper) ||
            !LineSegment3d.TryCreate(upper.End, lower.Start, out var western))
            return false;

        edges = [lower, eastern, upper, western];
        return true;
    }

    /// <summary>Creates a regular polygon in a plane parallel to world XY, starting on the positive X radius and winding counterclockwise.</summary>
    /// <param name="center">The center of the circumscribed circle.</param>
    /// <param name="sideCount">The number of sides, from three to the maximum array length.</param>
    /// <param name="radius">The positive radius of the circumscribed circle.</param>
    /// <param name="edges">The ordered, closed sequence of edges on success or an empty array on failure.</param>
    /// <returns>False if the count or radius is invalid, the bounding extents exceed the native coordinate range, or an edge collapses.</returns>
    public static bool TryCreateRegularPolygon(Point3d center, int sideCount, double radius, out LineSegment3d[] edges)
    {
        edges = [];
        var startX = center.X + radius;
        if (sideCount < 3 || sideCount > Array.MaxLength || !(radius > 0) ||
            !HasOutlineBounds(center.X - radius, startX, center.Y - radius, center.Y + radius, center.Z))
            return false;

        var result = new LineSegment3d[sideCount];
        var step = Math.Tau / sideCount;
        var first = new Point3d(startX, center.Y, center.Z);
        var previous = first;
        for (var i = 1; i < sideCount; i++)
        {
            var (sin, cos) = Math.SinCos(step * i);
            var current = new Point3d(center.X + radius * cos, center.Y + radius * sin, center.Z);
            if (!LineSegment3d.TryCreate(previous, current, out result[i - 1]))
                return false;
            previous = current;
        }
        if (!LineSegment3d.TryCreate(previous, first, out result[^1]))
            return false;

        edges = result;
        return true;
    }

    private static bool HasOutlineBounds(double left, double right, double bottom, double top, double z) =>
        left >= -OutlineCoordinateLimit && right <= OutlineCoordinateLimit &&
        bottom >= -OutlineCoordinateLimit && top <= OutlineCoordinateLimit && Math.Abs(z) <= OutlineCoordinateLimit;
}
