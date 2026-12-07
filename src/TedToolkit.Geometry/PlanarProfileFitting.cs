// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's prism/fit.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>Fits sampled planar sections to whole circles or polygons.</summary>
public static class PlanarProfileFitting
{
    /// <summary>Fits an ordered, cyclic chain of section nodes as a circle or a polygon.</summary>
    /// <param name="points">The sampled boundary in traversal order, omitting the duplicated final point.</param>
    /// <param name="tolerance">The permitted deviation of a sampled chord from the circle.</param>
    /// <param name="epsilon">The base node tolerance for radial deviation and straight runs.</param>
    /// <returns>A full circular arc when the nodes and their chords qualify, or a closed loop of polygon sides.</returns>
    /// <remarks>A circular fit has counterclockwise winding. Polygon sides follow the input node order.
    /// A mesh conversion can subsequently verify the fit against the mesh.</remarks>
    /// <exception cref="ArgumentException">The input contains a nonfinite coordinate or exceeds the profile limit.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A tolerance is invalid.</exception>
    /// <exception cref="InvalidOperationException">The permitted number of node tests was exceeded.</exception>
    public static PlanarProfileLoop FitLoop(ReadOnlySpan<Point2d> points, double tolerance, double epsilon)
    {
        CheckDistance(tolerance, nameof(tolerance));
        CheckPoints(points, epsilon);
        if (ReadCircularFit(points, tolerance, epsilon) is { } circle)
            return new([new ProfileArc(circle.Center, circle.Radius, 0, Math.Tau)]);
        var corners = JoinStraightRunsCore(points, epsilon);
        var segments = ImmutableArray.CreateBuilder<PlanarProfileSegment>(corners.Length);
        for (var i = 0; i < corners.Length; i++)
            segments.Add(new ProfileLine(corners[i], corners[(i + 1) % corners.Length]));
        return new(segments.MoveToImmutable());
    }

    /// <summary>Returns the polygon corners of a closed chain sampled along straight runs.</summary>
    /// <param name="points">The cyclic node sequence without an extra closing point.</param>
    /// <param name="epsilon">The base distance. Every intermediate node must be within three times this value of its replacement side.</param>
    /// <returns>The remaining original nodes in cyclic order. The first input node can be removed from a straight run that wraps the seam.</returns>
    /// <inheritdoc cref="FitLoop" path="/exception"/>
    public static ImmutableArray<Point2d> JoinStraightRuns(ReadOnlySpan<Point2d> points, double epsilon)
    {
        CheckPoints(points, epsilon);
        return JoinStraightRunsCore(points, epsilon);
    }

    private static ProfileCircle? ReadCircularFit(ReadOnlySpan<Point2d> points, double tolerance, double epsilon)
    {
        if (points.Length < 12)
            return null;
        var first = points[0];
        var u = points[points.Length / 3].OffsetFrom(first);
        var v = points[2 * points.Length / 3].OffsetFrom(first);
        var det = 2 * u.Cross(v);
        if (!(Math.Abs(det) > epsilon * epsilon))
            return null;
        var uu = u.LengthSquared;
        var vv = v.LengthSquared;
        var center = new Point2d(first.X + (v.Y * uu - u.Y * vv) / det,
            first.Y + (u.X * vv - v.X * uu) / det);
        var radius = Distance(center, first);
        if (!(radius > epsilon && double.IsFinite(radius)))
            return null;
        foreach (var point in points)
            if (!(Math.Abs(Distance(center, point) - radius) <= epsilon * 3))
                return null;

        var total = 0d;
        var direction = 0d;
        for (var i = 0; i < points.Length; i++)
        {
            var a = points[i].OffsetFrom(center);
            var b = points[(i + 1) % points.Length].OffsetFrom(center);
            var signed = Math.Atan2(a.Cross(b), a.Dot(b));
            var angle = Math.Abs(signed);
            if (direction == 0)
                direction = Math.CopySign(1, signed);
            if (!(signed * direction > 0 && angle <= Math.PI / 6 + 1e-8 &&
                  radius * (1 - Math.Cos(angle * .5)) + epsilon * 10 <= tolerance))
                return null;
            total += signed;
        }
        return Math.Abs(Math.Abs(total) - Math.Tau) <= 1e-7 ? new(center, radius) : null;
    }

    private static ImmutableArray<Point2d> JoinStraightRunsCore(ReadOnlySpan<Point2d> points, double epsilon)
    {
        if (points.Length <= 3)
            return [.. points];
        var allowance = epsilon * 3;
        var bound = (long)points.Length * points.Length + points.Length;
        var tests = 0L;
        var kept = new List<int> { 0 };
        var start = 0;
        var end = 2;
        while (end <= points.Length)
        {
            if (IsStraightRun(points, start, end, allowance, bound, ref tests))
            {
                end++;
                continue;
            }
            start = end - 1;
            kept.Add(start);
            end = start + 2;
        }

        var first = kept.Count > 3 && IsStraightRun(points, kept[^1], kept[1] + points.Length, allowance, bound, ref tests)
            ? 1 : 0;
        var corners = ImmutableArray.CreateBuilder<Point2d>(kept.Count - first);
        for (var i = first; i < kept.Count; i++)
            corners.Add(points[kept[i]]);
        return corners.MoveToImmutable();
    }

    private static bool IsStraightRun(ReadOnlySpan<Point2d> points, int first, int last, double allowance, long bound, ref long tests)
    {
        var a = points[first % points.Length];
        var direction = points[last % points.Length].OffsetFrom(a);
        var denominator = direction.LengthSquared;
        for (var i = first + 1; i < last; i++)
        {
            if (++tests > bound)
                throw new InvalidOperationException("Sampled section fitting exceeded the straight-run node budget.");
            var p = points[i % points.Length];
            var fraction = p.OffsetFrom(a).Dot(direction) / denominator;
            var t = denominator > 0 && double.IsFinite(denominator) && double.IsFinite(fraction) ? Math.Clamp(fraction, 0, 1) : 0;
            if (Distance(a.Along(direction, t), p) > allowance)
                return false;
        }
        return true;
    }

    private static double Distance(Point2d a, Point2d b) => double.Hypot(a.X - b.X, a.Y - b.Y);

    private static void CheckPoints(ReadOnlySpan<Point2d> points, double epsilon)
    {
        CheckDistance(epsilon, nameof(epsilon));
        if (points.Length > PlanarProfileLoop.MaximumSegmentCount)
            throw new ArgumentException("The sampled section exceeds the profile size limit.", nameof(points));
        foreach (var p in points)
            if (!(double.IsFinite(p.X) && double.IsFinite(p.Y)))
                throw new ArgumentException("Section points must be finite.", nameof(points));
    }

    private static void CheckDistance(double value, string parameter)
    {
        if (!(value >= 0 && double.IsFinite(value)))
            throw new ArgumentOutOfRangeException(parameter, "The distance must be finite and nonnegative.");
    }
}
