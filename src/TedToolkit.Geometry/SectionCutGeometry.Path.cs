// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's geom/section_reach.rs.

namespace TedToolkit.Geometry;

public static partial class SectionCutGeometry
{
    /// <summary>Collapses sub-tolerance interior jogs of an orthogonal cutting path and joins straight runs.</summary>
    /// <param name="points">The cutting path with right-angle turns at interior points.</param>
    /// <param name="tolerance">An inner step at or below this length is closed by shifting the next leg.</param>
    /// <remarks>The end legs are kept regardless of length. A following turn absorbs the shift without moving the remaining leg.</remarks>
    public static Point2d[] CloseShortSteps(ReadOnlySpan<Point2d> points, double tolerance)
    {
        var path = new List<Point2d>(points.Length);
        foreach (var point in points)
            path.Add(point);
        var i = 2;
        while (i + 1 < path.Count)
        {
            var step = path[i].OffsetFrom(path[i - 1]);
            if (double.Hypot(step.X, step.Y) <= tolerance)
            {
                path[i + 1] = path[i + 1].Along(step, -1);
                path.RemoveAt(i);
                i = Math.Max(i - 1, 2);
            }
            else
                i++;
        }
        var joined = new Point2d[path.Count];
        var count = 0;
        foreach (var point in path)
        {
            if (count > 1 && ContinuesStraight(joined[count - 2], joined[count - 1], point, tolerance))
                count--;
            joined[count++] = point;
        }
        return count == joined.Length ? joined : joined[..count];
    }

    /// <summary>Finds the shortest interior segment whose length is at or below tolerance.</summary>
    /// <returns>The segment length, or null if all interior segments are longer.</returns>
    public static double? GetShortestClosingStep(ReadOnlySpan<Point2d> points, double tolerance)
    {
        double? shortest = null;
        for (var i = 2; i < points.Length - 1; i++)
        {
            var length = StepLength(points[i - 1], points[i]);
            if (length <= tolerance && (shortest is null || length < shortest.Value))
                shortest = length;
        }
        return shortest;
    }

    /// <summary>Finds the smallest new interior step left when individually short steps accumulate past tolerance.</summary>
    /// <returns>The introduced segment length, or null when no accumulated step remains.</returns>
    public static double? GetAccumulatedStep(ReadOnlySpan<Point2d> points, double tolerance)
    {
        var lengths = new double[Math.Max(0, points.Length - 3)];
        var sum = 0d;
        for (var i = 0; i < lengths.Length; i++)
        {
            var length = StepLength(points[i + 1], points[i + 2]);
            lengths[i] = length;
            if (length <= tolerance)
                sum += length;
        }
        if (!(sum > 0))
            return null;
        var closed = CloseShortSteps(points, tolerance);
        double? shortest = null;
        for (var i = 2; i < closed.Length - 1; i++)
        {
            var length = StepLength(closed[i - 1], closed[i]);
            if (length > tolerance && length <= sum * (1 + 1e-9) &&
                (shortest is null || length < shortest.Value) &&
                !Array.Exists(lengths, original => Math.Abs(original - length) <= 1e-12 * (1 + length)))
                shortest = length;
        }
        return shortest;
    }

    private static bool ContinuesStraight(Point2d first, Point2d middle, Point2d last, double tolerance)
    {
        var incoming = middle.OffsetFrom(first);
        var outgoing = last.OffsetFrom(middle);
        var length = Math.Max(double.Hypot(incoming.X, incoming.Y), 2.2250738585072014e-308);
        return incoming.Dot(outgoing) > 0 && Math.Abs(incoming.Cross(outgoing)) / length <= tolerance;
    }

    private static double StepLength(Point2d first, Point2d second) => double.Hypot(second.X - first.X, second.Y - first.Y);
}
