// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts cad-geom/src/circle_points.rs::line_ends, along and moved_along.

namespace TedToolkit.Geometry;

/// <summary>Finds drawing centre-line endpoints and constrains a dragged stroke to its own direction.</summary>
public static class DrawingCentreLineGeometry
{
    /// <summary>Gets the indices of the two ends of a set of points on one line.</summary>
    /// <param name="points">The points in their original order.</param>
    /// <param name="ends">The first point's farthest peer and then that point's farthest peer.</param>
    /// <returns>False for an empty set. A single point supplies both ends.</returns>
    /// <remarks>Equal distances select the later source index. The points are assumed to lie on one line.</remarks>
    public static bool TryGetLineEnds(ReadOnlySpan<Point2d> points, out (int First, int Second) ends)
    {
        ends = default;
        if (points.IsEmpty)
            return false;
        var first = FarthestFrom(points, points[0]);
        ends = (first, FarthestFrom(points, points[first]));
        return true;
    }

    /// <summary>Measures the signed part of a pointer displacement along a centre mark or centre-line stroke.</summary>
    /// <param name="from">The other end of the stroke.</param>
    /// <param name="end">The end being dragged.</param>
    /// <param name="by">The displacement of the pointer in the drawing plane.</param>
    /// <param name="distance">The signed stroke displacement in drawing units on success.</param>
    /// <returns>False when the stroke's direction is nonfinite or its length is at most 10⁻⁹, or the pointer displacement is nonfinite.</returns>
    public static bool TryGetAlongDisplacement(Point2d from, Point2d end, Vector2d by, out double distance)
    {
        distance = default;
        if (!TryDirection(from, end, out var direction) || !double.IsFinite(by.X) || !double.IsFinite(by.Y))
            return false;
        distance = by.Dot(direction);
        return true;
    }

    /// <summary>Moves the end of a drawing stroke by a signed distance in its own direction.</summary>
    /// <param name="from">The unchanged other endpoint of the stroke.</param>
    /// <param name="end">The original endpoint to move.</param>
    /// <param name="distance">The displacement along the stroke, negative toward <paramref name="from"/>.</param>
    /// <param name="moved">The new endpoint on success.</param>
    /// <returns>False when the stroke's direction is nonfinite or its length is at most 10⁻⁹, or the displacement is nonfinite.</returns>
    public static bool TryMoveAlongStroke(Point2d from, Point2d end, double distance, out Point2d moved)
    {
        moved = default;
        if (!TryDirection(from, end, out var direction) || !double.IsFinite(distance))
            return false;
        moved = end.Along(direction, distance);
        return true;
    }

    private static int FarthestFrom(ReadOnlySpan<Point2d> points, Point2d from)
    {
        var farthest = 0;
        var greatest = DistanceOrder(points[0], from);
        for (var i = 1; i < points.Length; i++)
        {
            var candidate = DistanceOrder(points[i], from);
            if (candidate < greatest)
                continue;
            greatest = candidate;
            farthest = i;
        }
        return farthest;

        static ulong DistanceOrder(Point2d point, Point2d origin)
        {
            var delta = point.OffsetFrom(origin);
            var distance = double.Hypot(delta.X, delta.Y);
            // Native chooses by IEEE 754 total order and keeps the last equal distance.
            const ulong sign = 1UL << 63;
            var bits = BitConverter.DoubleToUInt64Bits(distance);
            return (bits & sign) == 0 ? bits | sign : ~bits;
        }
    }

    private static bool TryDirection(Point2d from, Point2d end, out Vector2d direction)
    {
        direction = default;
        var delta = end.OffsetFrom(from);
        var length = double.Hypot(delta.X, delta.Y);
        if (!(length > 1e-9 && double.IsFinite(length)))
            return false;
        direction = new(delta.X / length, delta.Y / length);
        return true;
    }
}
