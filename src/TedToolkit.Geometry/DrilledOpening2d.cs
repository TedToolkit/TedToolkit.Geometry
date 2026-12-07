// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore/src/geom/board_drill.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>A circular or stadium-shaped opening in a plane.</summary>
/// <param name="Center">The center of the opening.</param>
/// <param name="Width">The full length along the oriented width axis.</param>
/// <param name="Height">The full length across the width axis.</param>
/// <param name="AngleRadians">The angle of the width axis counterclockwise from positive X.</param>
public readonly record struct DrilledOpening2d(Point2d Center, double Width, double Height, double AngleRadians)
{
    /// <summary>Gets the angle from positive X toward <paramref name="to"/>, measured at <paramref name="from"/>.</summary>
    /// <remarks>Coincident points or nonfinite coordinate differences give zero.</remarks>
    public static double GetDirectionAngle(Point2d from, Point2d to)
    {
        var direction = to.OffsetFrom(from);
        return direction == default || !double.IsFinite(direction.MaximumMagnitude) ? 0 : Math.Atan2(direction.Y, direction.X);
    }

    /// <summary>Determines whether the opening touches or crosses any of the supplied cyclic outlines.</summary>
    /// <param name="loops">The polygonal outer outlines or cutouts.</param>
    /// <returns>True when an outline segment is within the radius of the center segment.</returns>
    public bool ReachesOutlines(ReadOnlySpan<ImmutableArray<Point2d>> loops)
    {
        if (!TryGetShape(out var shape))
            return false;
        var centerline = new PlanarBoundarySegment(shape.Start, shape.End);
        foreach (var loop in loops)
        {
            if (loop.IsDefaultOrEmpty)
                continue;
            for (var i = 0; i < loop.Length; i++)
            {
                var a = loop[i];
                var b = loop[(i + 1) % loop.Length];
                if (!a.IsFinite || !b.IsFinite || Center.X < Math.Min(a.X, b.X) - shape.Reach ||
                    Center.X > Math.Max(a.X, b.X) + shape.Reach || Center.Y < Math.Min(a.Y, b.Y) - shape.Reach ||
                    Center.Y > Math.Max(a.Y, b.Y) + shape.Reach)
                    continue;
                if (centerline.DistanceTo(new PlanarBoundarySegment(a, b)) <= shape.Radius)
                    return true;
            }
        }
        return false;
    }

    /// <summary>Determines whether a point lies on the circular or stadium wall.</summary>
    /// <remarks>The allowed distance is 0.6 percent of the radius or 1e-6, whichever is larger.</remarks>
    public bool IsOnWall(Point2d point) => TryGetShape(out var shape) && IsOnWall(point, shape, 0);

    /// <summary>Determines whether every sampled point of a side lies on the opening's wall.</summary>
    /// <param name="points">The samples on the side. At least one point is required.</param>
    /// <param name="chordSag">An optional nonnegative wall error allowance for straight chords.</param>
    /// <returns>True when every point meets the wall tolerance.</returns>
    public bool IsSideOnWall(ReadOnlySpan<Point2d> points, double chordSag)
    {
        if (points.IsEmpty || !(chordSag >= 0 && double.IsFinite(chordSag)) || !TryGetShape(out var shape))
            return false;
        foreach (var point in points)
            if (!IsOnWall(point, shape, chordSag))
                return false;
        return true;
    }

    private static bool IsOnWall(Point2d point, OpeningShape shape, double chordSag)
    {
        if (!point.IsFinite)
            return false;
        var distance = new PlanarBoundarySegment(shape.Start, shape.End).DistanceTo(point);
        return Math.Abs(distance - shape.Radius) <= Math.Max(1e-6, Math.Max(chordSag, shape.Radius * .006));
    }

    private bool TryGetShape(out OpeningShape shape)
    {
        shape = default;
        if (!Center.IsFinite || !(Width >= 0 && double.IsFinite(Width) && Height >= 0 && double.IsFinite(Height)) ||
            !double.IsFinite(AngleRadians))
            return false;
        var smaller = Math.Min(Width, Height);
        var radius = smaller * .5;
        var half = (Math.Max(Width, Height) - smaller) * .5;
        var (sin, cos) = Math.SinCos(Width >= Height ? AngleRadians : AngleRadians + Math.PI / 2);
        var direction = new Vector2d(cos, sin);
        shape = new(Center.Along(direction, -half), Center.Along(direction, half), radius, half + radius);
        return true;
    }

    private readonly record struct OpeningShape(Point2d Start, Point2d End, double Radius, double Reach);
}
