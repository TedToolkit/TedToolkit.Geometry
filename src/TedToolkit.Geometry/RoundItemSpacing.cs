// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore/src/geom/hole_spacing.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>A circle or cylinder represented by a point on its axis and its axis direction.</summary>
/// <param name="Center">A center of the item before projection.</param>
/// <param name="Axis">A finite nonzero direction of the item.</param>
public readonly record struct RoundItem(Point3d Center, Vector3d Axis);

/// <summary>The arrangement of the projected centers.</summary>
public enum RoundItemPattern
{
    /// <summary>The centers lie in a straight row.</summary>
    Line,
    /// <summary>The centers lie along a circle.</summary>
    Circle,
    /// <summary>The centers retain their input order.</summary>
    Unclassified,
}

/// <summary>A circle fitted to the projected centers and the angles between their neighbors.</summary>
/// <param name="Diameter">The fitted diameter.</param>
/// <param name="Center">The fitted center in the projection plane.</param>
/// <param name="AnglesDegrees">The positive successive angles, including the closing angle.</param>
/// <param name="PitchDegrees">The nominal angle for evenly spaced centers.</param>
public sealed record RoundItemPitchCircle(double Diameter, Point3d Center, ImmutableArray<double> AnglesDegrees, double? PitchDegrees);

/// <summary>One spacing measurement between neighboring projected centers.</summary>
/// <param name="Centers">The segment joining the two projected centers.</param>
/// <param name="Length">The distance between the centers in model units.</param>
public readonly record struct RoundItemGap(LineSegment3d Centers, double Length);

/// <summary>The projected arrangement and its measured center-to-center spacing.</summary>
/// <param name="Pattern">The arrangement of the centers.</param>
/// <param name="Order">The original item indices in measurement order.</param>
/// <param name="Gaps">Successive center-to-center measurements. A circle includes a closing gap.</param>
/// <param name="Span">The distance between the first and last ordered centers.</param>
/// <param name="IsEven">Whether all gaps agree within the model-size tolerance.</param>
/// <param name="Pitch">The average even gap or the most common repeated gap, if any.</param>
/// <param name="OddGaps">The indices of the gaps outside the pitch tolerance.</param>
/// <param name="Circle">The fitted circle when the centers lie on one circle.</param>
public sealed record RoundItemSpacingResult(RoundItemPattern Pattern, ImmutableArray<int> Order, ImmutableArray<RoundItemGap> Gaps,
    double Span, bool IsEven, double? Pitch, ImmutableArray<int> OddGaps, RoundItemPitchCircle? Circle);

/// <summary>Measures spacing between circles and cylinders sharing a common axis direction.</summary>
public static class RoundItemSpacing
{
    /// <summary>The greatest number of centers in one measurement.</summary>
    public const int MaximumItems = 64;

    /// <summary>Projects the centers onto the first item's section plane and measures their arrangement.</summary>
    /// <param name="items">Two to 64 circles or cylinders with parallel axes. Components must be within ±1e9.</param>
    /// <returns>Projected order, spacings, and the fitted circle when applicable.</returns>
    /// <exception cref="ArgumentException">The inputs are outside the supported range, the axes disagree, or two centers coincide.</exception>
    public static RoundItemSpacingResult Measure(ReadOnlySpan<RoundItem> items)
    {
        if (items.Length is < 2 or > MaximumItems)
            throw new ArgumentException("Provide two to 64 round items.", nameof(items));
        if (!items[0].Axis.TryNormalizeDirection(out var normal))
            throw new ArgumentException("Each axis needs a finite nonzero direction.", nameof(items));

        var origin = items[0].Center;
        var points = new Point3d[items.Length];
        for (var i = 0; i < items.Length; i++)
        {
            var item = items[i];
            if (!(item.Center.OffsetFrom(default).MaximumMagnitude <= 1e9) || !(item.Axis.MaximumMagnitude <= 1e9) ||
                !item.Axis.TryNormalizeDirection(out var axis))
                throw new ArgumentException("Each center and axis needs finite components within ±1e9, and the axis must be nonzero.", nameof(items));
            if (axis.Cross(normal).Length > 1e-6)
                throw new ArgumentException("All items must share one axis direction.", nameof(items));
            points[i] = item.Center.Along(normal, -item.Center.OffsetFrom(origin).Dot(normal));
        }

        var first = 0;
        var last = 1;
        var size = 0d;
        var minimumSeparation = double.PositiveInfinity;
        for (var i = 0; i < points.Length; i++)
            for (var j = i + 1; j < points.Length; j++)
            {
                var gap = Distance(points[i], points[j]);
                minimumSeparation = Math.Min(minimumSeparation, gap);
                if (gap > size)
                    (first, last, size) = (i, j, gap);
            }
        var tolerance = ModelingTolerance.ZoneFromSize(size);
        if (minimumSeparation <= tolerance)
            throw new ArgumentException("Two projected items share a center within the model-size tolerance.", nameof(items));

        var a = points[first];
        var u = points[last].OffsetFrom(a).Divide(size);
        var v = normal.Cross(u);
        var planar = new Point2d[points.Length];
        Point2d farthestOffLine = default;
        for (var i = 0; i < points.Length; i++)
        {
            var p = points[i].OffsetFrom(a);
            planar[i] = new(p.Dot(u), p.Dot(v));
            if (Math.Abs(planar[i].Y) > Math.Abs(farthestOffLine.Y))
                farthestOffLine = planar[i];
        }

        var order = Enumerable.Range(0, points.Length).ToArray();
        var pattern = RoundItemPattern.Unclassified;
        RoundItemPitchCircle? circle = null;
        if (Math.Abs(farthestOffLine.Y) <= tolerance)
        {
            pattern = RoundItemPattern.Line;
            Array.Sort(order, (left, right) => planar[left].X.CompareTo(planar[right].X));
        }
        else
        {
            // Fit the circumcircle through the farthest pair and the center farthest from their line.
            var (x, y) = farthestOffLine;
            var cx = .5 * size;
            var cy = (x * x + y * y - size * x) / (2 * y);
            var radius = double.Hypot(cx, cy);
            if (double.IsFinite(radius) && planar.All(p => Math.Abs(double.Hypot(p.X - cx, p.Y - cy) - radius) <= tolerance))
            {
                pattern = RoundItemPattern.Circle;
                var start = Angle(planar[0]);
                var angles = planar.Select(p =>
                {
                    var turn = (Angle(p) - start) % Math.Tau;
                    return turn < 0 ? turn + Math.Tau : turn;
                }).ToArray();
                Array.Sort(order, (left, right) => angles[left].CompareTo(angles[right]));
                var differences = ImmutableArray.CreateBuilder<double>(angles.Length);
                for (var i = 1; i < order.Length; i++)
                    differences.Add(double.RadiansToDegrees(angles[order[i]] - angles[order[i - 1]]));
                differences.Add(double.RadiansToDegrees(Math.Tau - angles[order[^1]]));
                circle = new(2 * radius, a.Along(u, cx).Along(v, cy), differences.MoveToImmutable(), null);

                double Angle(Point2d p) => Math.Atan2(p.Y - cy, p.X - cx);
            }
        }

        var count = pattern == RoundItemPattern.Circle ? order.Length : order.Length - 1;
        var gaps = ImmutableArray.CreateBuilder<RoundItemGap>(count);
        var lengths = new double[count];
        for (var i = 0; i < count; i++)
        {
            var start = points[order[i]];
            var end = points[order[(i + 1) % order.Length]];
            lengths[i] = Distance(start, end);
            gaps.Add(new(new(start, end), lengths[i]));
        }
        var even = lengths.Max() - lengths.Min() <= tolerance;
        var pitch = even ? lengths.Sum() / lengths.Length : ReadPitch(lengths, tolerance);
        var odd = pitch is { } common && !even
            ? Enumerable.Range(0, count).Where(i => Math.Abs(lengths[i] - common) > tolerance).ToImmutableArray()
            : [];
        if (even && circle is not null)
            circle = circle with { PitchDegrees = 360d / count };
        return new(pattern, [.. order], gaps.MoveToImmutable(), Distance(points[order[0]], points[order[^1]]),
            even, pitch, odd, circle);
    }

    private static double Distance(Point3d first, Point3d second) => Math.Sqrt(first.OffsetFrom(second).LengthSquared);

    private static double? ReadPitch(double[] lengths, double tolerance)
    {
        var mostMatches = 1;
        var pitch = double.PositiveInfinity;
        foreach (var value in lengths)
        {
            var matches = lengths.Count(candidate => Math.Abs(candidate - value) <= tolerance);
            if (matches > mostMatches || matches == mostMatches && matches >= 2 && value < pitch)
                (mostMatches, pitch) = (matches, value);
        }
        return mostMatches > 1 ? pitch : null;
    }
}
