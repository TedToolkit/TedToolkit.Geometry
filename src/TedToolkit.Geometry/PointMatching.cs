// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's query/point_identity.rs and geom/tools.rs.

namespace TedToolkit.Geometry;

/// <summary>The nearest neighbor of an indexed point and the two shortest distances.</summary>
/// <param name="NearestIndex">The first nearest neighbor's index, or null for a single-point set.</param>
/// <param name="IsWithinTolerance">Whether the nearest distance is strictly below the requested tolerance.</param>
/// <param name="NearestDistance">The first distance in model units, or positive infinity when absent or unrepresentable.</param>
/// <param name="SecondNearestDistance">The second distance in model units, or positive infinity when absent or unrepresentable.</param>
public readonly record struct PointNeighborMatch(int? NearestIndex, bool IsWithinTolerance, double NearestDistance,
    double SecondNearestDistance);

/// <summary>Finds geometric matches and neighbors in point sets.</summary>
public static class PointMatching
{
    /// <summary>The maximum number of entries in either set for ordered correspondence.</summary>
    public const int MaximumOrderedPointCount = 20_000;

    /// <summary>Measures the two shortest distances to other entries in the set.</summary>
    /// <param name="points">The finite points to search.</param>
    /// <param name="targetIndex">The index of the point to compare. This entry is excluded from the candidates.</param>
    /// <param name="tolerance">The finite nonnegative matching tolerance in model units.</param>
    /// <returns>The first nearest neighbor among exact distance ties, including when it falls outside the tolerance.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The index or tolerance is invalid.</exception>
    /// <exception cref="ArgumentException">The set contains a nonfinite point.</exception>
    public static PointNeighborMatch FindNearestNeighbor(ReadOnlySpan<Point3d> points, int targetIndex, double tolerance)
    {
        ArgumentOutOfRangeException.ThrowIfNegative(targetIndex);
        ArgumentOutOfRangeException.ThrowIfGreaterThanOrEqual(targetIndex, points.Length);
        if (!(tolerance >= 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));

        int? nearestIndex = null;
        var nearest = double.PositiveInfinity;
        var second = double.PositiveInfinity;
        var target = points[targetIndex];
        for (var i = 0; i < points.Length; i++)
        {
            if (!points[i].IsFinite)
                throw new ArgumentException("All points must be finite.", nameof(points));
            if (i == targetIndex)
                continue;

            var distance = points[i].OffsetFrom(target).Length;
            if (nearestIndex is null || distance < nearest)
            {
                nearestIndex = i;
                second = nearest;
                nearest = distance;
            }
            else if (distance < second)
                second = distance;
        }

        return new(nearestIndex, nearest < tolerance, nearest, second);
    }

    /// <summary>Checks whether each candidate is a nearby and unambiguous match for the point at the same index.</summary>
    /// <param name="original">Up to 20,000 original finite points.</param>
    /// <param name="candidates">The same number of finite points, in their proposed matching order.</param>
    /// <param name="relativeTolerance">The positive finite displacement limit relative to one plus the larger position norm.</param>
    /// <param name="candidateBudget">The maximum number of candidate entries inspected, including the expected matches.</param>
    /// <returns>True when all pairs pass. Exceeding the budget or the finite arithmetic range returns false.</returns>
    /// <remarks>A proposed match must be closer than three quarters of the distance to every other candidate.</remarks>
    /// <exception cref="ArgumentException">The point counts differ, exceed 20,000, or a point is nonfinite.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is nonpositive or nonfinite, or the budget is negative.</exception>
    public static bool HasOrderedNearbyCorrespondence(ReadOnlySpan<Point2d> original, ReadOnlySpan<Point2d> candidates,
        double relativeTolerance, int candidateBudget)
    {
        if (original.Length > MaximumOrderedPointCount || original.Length != candidates.Length)
            throw new ArgumentException("Both sets must have the same number of points, up to 20,000.", nameof(candidates));
        if (!(relativeTolerance > 0 && double.IsFinite(relativeTolerance)))
            throw new ArgumentOutOfRangeException(nameof(relativeTolerance));
        if (candidateBudget < 0)
            throw new ArgumentOutOfRangeException(nameof(candidateBudget));

        var byX = new IndexedPoint[candidates.Length];
        for (var i = 0; i < candidates.Length; i++)
        {
            if (!IsFinite(original[i]))
                throw new ArgumentException("All points must be finite.", nameof(original));
            if (!IsFinite(candidates[i]))
                throw new ArgumentException("All points must be finite.", nameof(candidates));
            byX[i] = new(candidates[i], i);
        }
        var byY = (IndexedPoint[])byX.Clone();
        Array.Sort(byX, static (a, b) => Compare(a, b, useY: false));
        Array.Sort(byY, static (a, b) => Compare(a, b, useY: true));

        for (var i = 0; i < original.Length; i++)
        {
            var p = original[i];
            var q = candidates[i];
            var displacement = double.Hypot(p.X - q.X, p.Y - q.Y);
            var scale = 1 + Math.Max(double.Hypot(p.X, p.Y), double.Hypot(q.X, q.Y));
            var limit = relativeTolerance * scale;
            var radius = 2 * displacement;
            var xMin = p.X - radius;
            var xMax = p.X + radius;
            var yMin = p.Y - radius;
            var yMax = p.Y + radius;
            if (!(displacement <= limit && double.IsFinite(limit) && double.IsFinite(xMin) &&
                double.IsFinite(xMax) && double.IsFinite(yMin) && double.IsFinite(yMax)))
                return false;

            // Twice the actual displacement contains every possible competitor to the
            // uniqueness threshold, even when a distant origin makes the tolerance large.
            var xRange = FindRange(byX, xMin, xMax, useY: false);
            var yRange = FindRange(byY, yMin, yMax, useY: true);
            var entries = xRange.Length <= yRange.Length ? byX.AsSpan(xRange.Start, xRange.Length) : byY.AsSpan(yRange.Start, yRange.Length);
            foreach (var entry in entries)
            {
                if (candidateBudget-- == 0)
                    return false;
                if (entry.Index == i)
                    continue;
                var distance = double.Hypot(p.X - entry.Point.X, p.Y - entry.Point.Y);
                if (!double.IsFinite(distance) || displacement >= .75 * distance)
                    return false;
            }
        }
        return true;
    }

    private static bool IsFinite(Point2d point) => double.IsFinite(point.X) && double.IsFinite(point.Y);

    private static (int Start, int Length) FindRange(IndexedPoint[] entries, double min, double max, bool useY)
    {
        var first = FindPartition(entries, min, useY, includeEqual: false);
        return (first, FindPartition(entries, max, useY, includeEqual: true) - first);
    }

    private static int FindPartition(IndexedPoint[] entries, double limit, bool useY, bool includeEqual)
    {
        var start = 0;
        var end = entries.Length;
        while (start < end)
        {
            var mid = start + (end - start) / 2;
            var coordinate = entries[mid].Coordinate(useY);
            if (coordinate < limit || (includeEqual && coordinate == limit))
                start = mid + 1;
            else
                end = mid;
        }
        return start;
    }

    private static int Compare(IndexedPoint a, IndexedPoint b, bool useY)
    {
        var order = a.Coordinate(useY).CompareTo(b.Coordinate(useY));
        return order != 0 ? order : a.Index.CompareTo(b.Index);
    }

    private readonly record struct IndexedPoint(Point2d Point, int Index)
    {
        internal double Coordinate(bool useY) => useY ? Point.Y : Point.X;
    }
}
