// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's geom/polyline.rs.

namespace TedToolkit.Geometry;

public sealed partial class Polyline3d
{
    /// <summary>Removes vertices while keeping the original samples within the tolerance of their replacement segments.</summary>
    /// <param name="tolerance">The permitted model-space deviation. Nonpositive values disable the first pass.</param>
    /// <param name="minimumStep">Neighboring retained vertices closer than this distance may be merged. Nonpositive values disable merging.</param>
    /// <returns>A polyline with its endpoints and, for a closed loop, its farthest interior vertex preserved.</returns>
    public Polyline3d Simplify(double tolerance, double minimumStep = 0) =>
        new(SimplifyPoints(_points, tolerance, minimumStep));

    /// <summary>Simplifies an ordered list of samples and optionally merges nearby retained neighbors.</summary>
    /// <param name="points">Samples in traversal order. Lists of at most two samples are copied.</param>
    /// <param name="tolerance">The permitted model-space deviation. Nonpositive values and NaN disable the first pass.</param>
    /// <param name="minimumStep">Neighboring retained vertices closer than this distance may be merged. Nonpositive values disable merging.</param>
    /// <returns>The retained samples in their original order, including both endpoints of a nonempty list.</returns>
    /// <remarks>A finite positive tolerance retains samples with indeterminate distances. Merging rechecks
    /// all original samples in the combined span, including samples already removed by the first pass.</remarks>
    public static Point3d[] SimplifyPoints(ReadOnlySpan<Point3d> points, double tolerance, double minimumStep = 0)
    {
        var count = points.Length;
        if (count <= 2)
            return points.ToArray();

        var turn = FindLoopTurn(points);
        var keep = new bool[count];
        if (tolerance > 0)
            MarkRequiredVertices(points, tolerance, turn, keep);
        else
            Array.Fill(keep, true);

        var result = new List<Point3d> { points[0] };
        var previous = 0;
        var current = NextKept(keep, previous);
        while (current < count - 1)
        {
            var next = NextKept(keep, current);
            if (current == turn || !(minimumStep > 0 && points[current].OffsetFrom(points[previous]).Length < minimumStep) ||
                !CanMergeSpan(points, previous, next, tolerance))
            {
                result.Add(points[current]);
                previous = current;
            }
            current = next;
        }
        result.Add(points[^1]);
        return result.ToArray();
    }

    private static void MarkRequiredVertices(ReadOnlySpan<Point3d> points, double tolerance, int turn, bool[] keep)
    {
        var end = points.Length - 1;
        keep[0] = keep[end] = true;
        var pending = new Stack<(int Start, int End)>();
        if (turn > 0)
        {
            keep[turn] = true;
            pending.Push((0, turn));
            pending.Push((turn, end));
        }
        else
            pending.Push((0, end));
        while (pending.TryPop(out var span))
        {
            var segment = new LineSegment3d(points[span.Start], points[span.End]);
            var farthest = -1;
            var maximum = tolerance;
            for (var i = span.Start + 1; i < span.End; i++)
            {
                var distance = segment.ClosestPointTo(points[i]).Distance;
                if (double.IsNaN(distance))
                    distance = double.PositiveInfinity;
                if (distance > maximum)
                {
                    maximum = distance;
                    farthest = i;
                }
            }
            if (farthest < 0)
                continue;
            keep[farthest] = true;
            pending.Push((span.Start, farthest));
            pending.Push((farthest, span.End));
        }
    }

    private static int FindLoopTurn(ReadOnlySpan<Point3d> points)
    {
        var start = points[0];
        if (start != points[^1] || double.IsNaN(start.X) || double.IsNaN(start.Y) || double.IsNaN(start.Z))
            return -1;
        var farthest = 1;
        var maximum = double.NegativeInfinity;
        for (var i = 1; i < points.Length - 1; i++)
        {
            var distance = Math.Sqrt(points[i].OffsetFrom(start).LengthSquared);
            if (double.IsNaN(distance))
                distance = double.PositiveInfinity;
            if (distance >= maximum)
            {
                maximum = distance;
                farthest = i;
            }
        }
        return farthest;
    }

    private static int NextKept(bool[] keep, int index)
    {
        do
            index++;
        while (!keep[index]);
        return index;
    }

    private static bool CanMergeSpan(ReadOnlySpan<Point3d> points, int start, int end, double tolerance)
    {
        var segment = new LineSegment3d(points[start], points[end]);
        for (var i = start + 1; i < end; i++)
            if (!(segment.ClosestPointTo(points[i]).Distance <= tolerance))
                return false;
        return true;
    }
}
