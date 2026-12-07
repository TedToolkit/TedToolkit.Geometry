// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts bounded segment clearance in SolidCore's geom/paper_gaps.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>A directed segment between two points in the plane.</summary>
public readonly record struct PlanarSegment2d(Point2d Start, Point2d End)
{
    /// <summary>Gets the Euclidean distance between the endpoints.</summary>
    public double Length => Start.DistanceTo(End);
}

/// <summary>A convex quadrilateral with its vertices in boundary order.</summary>
public readonly record struct PlanarQuadrilateral2d(Point2d A, Point2d B, Point2d C, Point2d D);

/// <summary>A remaining segment and its distance along the original segment from its start.</summary>
public readonly record struct PlanarClearancePiece(PlanarSegment2d Segment, double Distance);

/// <summary>Constructs and clips bounded planar line segments.</summary>
public static class PlanarSegmentClearance
{
    private const double CoordinateLimit = 100_000;
    private const double MaximumMargin = 5_000;
    private const double MinimumLength = 1e-9;
    private const double AngularTolerance = 16 * 2.2204460492503131e-16;
    internal const int MaximumObstacles = 100_000;

    /// <summary>Tests whether a spatial segment has distinct endpoints after projection into the given plane axes.</summary>
    /// <param name="origin">The point mapped to the planar origin.</param>
    /// <param name="axisU">The unit direction of the first planar coordinate.</param>
    /// <param name="axisV">The perpendicular unit direction of the second planar coordinate.</param>
    /// <param name="segment">The spatial segment.</param>
    /// <returns>Whether the projected segment is finite and longer than 1e-9.</returns>
    public static bool HasDistinctProjectedEndpoints(Point3d origin, Vector3d axisU, Vector3d axisV, LineSegment3d segment)
    {
        var start = segment.Start.OffsetFrom(origin);
        var end = segment.End.OffsetFrom(origin);
        return TryExtend(new(new(start.Dot(axisU), start.Dot(axisV)), new(end.Dot(axisU), end.Dot(axisV))), 0, out _);
    }

    /// <summary>Constructs two axis-aligned segments through a center, extending beyond the given radius.</summary>
    /// <param name="center">The finite center position.</param>
    /// <param name="radius">The positive distance to extend from the center before applying the overshoot.</param>
    /// <param name="overshoot">The additional length on each end, from 0 through 5,000.</param>
    /// <param name="cross">The horizontal and vertical segments in positive coordinate directions on success.</param>
    /// <returns>Whether both segments fit within the coordinate limit of 100,000.</returns>
    public static bool TryCreateCenterCross(Point2d center, double radius, double overshoot,
        out (PlanarSegment2d Horizontal, PlanarSegment2d Vertical) cross)
    {
        cross = default;
        var half = radius + overshoot;
        if (!double.IsFinite(radius) || radius <= 0 || overshoot is not (>= 0 and <= MaximumMargin) ||
            !center.IsFinite || !(half > MinimumLength && Math.Abs(center.X) + half <= CoordinateLimit &&
                                               Math.Abs(center.Y) + half <= CoordinateLimit))
            return false;
        cross = (new(new(center.X - half, center.Y), new(center.X + half, center.Y)),
            new(new(center.X, center.Y - half), new(center.X, center.Y + half)));
        return true;
    }

    /// <summary>Extends both segment ends by the same distance along its direction.</summary>
    /// <param name="segment">The finite directed segment with length greater than 1e-9.</param>
    /// <param name="overshoot">The additional length on each end, from 0 through 5,000.</param>
    /// <param name="extended">The extended segment on success.</param>
    /// <returns>Whether both extended endpoints are finite.</returns>
    public static bool TryExtend(PlanarSegment2d segment, double overshoot, out PlanarSegment2d extended)
    {
        extended = default;
        if (!segment.Start.IsFinite || !segment.End.IsFinite || overshoot is not (>= 0 and <= MaximumMargin))
            return false;
        var delta = segment.End.OffsetFrom(segment.Start);
        var length = delta.Length;
        if (!double.IsFinite(length) || length <= MinimumLength)
            return false;
        var scale = overshoot / length;
        var start = segment.Start.Along(delta, -scale);
        var end = segment.End.Along(delta, scale);
        if (!start.IsFinite || !end.IsFinite)
            return false;
        extended = new(start, end);
        return true;
    }

    /// <summary>Removes crossings and convex quadrilateral interiors with the given clearance.</summary>
    /// <param name="segment">The directed segment to cut.</param>
    /// <param name="segments">The crossing or overlapping obstacle segments.</param>
    /// <param name="quadrilaterals">The convex obstacles in boundary order, with either winding.</param>
    /// <param name="margin">The clearance in planar units from 0 through 5,000.</param>
    /// <param name="pieces">The remaining parts and distances in original traversal order.</param>
    /// <returns>Whether the geometry and margin are valid. Complete removal succeeds with an empty result.</returns>
    /// <remarks>Coordinates are limited to ±100,000. The combined obstacle limit is 100,000.</remarks>
    public static bool TryCut(PlanarSegment2d segment, ReadOnlySpan<PlanarSegment2d> segments,
        ReadOnlySpan<PlanarQuadrilateral2d> quadrilaterals, double margin, out ImmutableArray<PlanarClearancePiece> pieces)
    {
        pieces = [];
        if (!IsBounded(segment.Start) || !IsBounded(segment.End) || margin is not (>= 0 and <= MaximumMargin) ||
            segments.Length > MaximumObstacles - quadrilaterals.Length)
            return false;
        var delta = segment.End.OffsetFrom(segment.Start);
        var length = delta.Length;
        if (length <= MinimumLength)
            return false;

        var exclusions = new List<(double Start, double End)>();
        foreach (var obstacle in segments)
            if (!TryExcludeSegment(segment.Start, delta, length, obstacle, margin / length, exclusions))
                return false;
        foreach (var obstacle in quadrilaterals)
            if (!TryExcludeQuadrilateral(segment.Start, delta, length, obstacle, margin, exclusions))
                return false;

        exclusions.Sort((a, b) => a.Start.CompareTo(b.Start));
        var visible = ImmutableArray.CreateBuilder<PlanarClearancePiece>();
        double start = 0;
        foreach (var (lower, upper) in exclusions)
        {
            if ((lower - start) * length > MinimumLength)
                visible.Add(new(new(segment.Start.Along(delta, start), segment.Start.Along(delta, lower)), start * length));
            start = Math.Max(start, upper);
        }
        if ((1 - start) * length > MinimumLength)
            visible.Add(new(new(segment.Start.Along(delta, start), segment.End), start * length));
        pieces = visible.ToImmutable();
        return true;
    }

    private static bool TryExcludeSegment(Point2d start, Vector2d delta, double length, PlanarSegment2d obstacle,
        double margin, List<(double Start, double End)> exclusions)
    {
        if (!IsBounded(obstacle.Start) || !IsBounded(obstacle.End))
            return false;
        var edge = obstacle.End.OffsetFrom(obstacle.Start);
        var edgeLength = edge.Length;
        if (edgeLength <= MinimumLength)
            return false;
        var offset = obstacle.Start.OffsetFrom(start);
        var denominator = delta.Cross(edge);
        if (Math.Abs(denominator) <= AngularTolerance * length * edgeLength)
        {
            if (Math.Abs(offset.Cross(delta)) <= MinimumLength * length)
            {
                var first = offset.Dot(delta) / delta.LengthSquared;
                var second = obstacle.End.OffsetFrom(start).Dot(delta) / delta.LengthSquared;
                var lower = Math.Max(0, Math.Min(first, second) - margin);
                var upper = Math.Min(1, Math.Max(first, second) + margin);
                if (lower < upper)
                    exclusions.Add((lower, upper));
            }
            return true;
        }
        var t = offset.Cross(edge) / denominator;
        var u = offset.Cross(delta) / denominator;
        if (t is >= 0 and <= 1 && u is >= 0 and <= 1)
            exclusions.Add((Math.Max(0, t - margin), Math.Min(1, t + margin)));
        return true;
    }

    private static bool TryExcludeQuadrilateral(Point2d start, Vector2d delta, double length,
        PlanarQuadrilateral2d obstacle, double margin, List<(double Start, double End)> exclusions)
    {
        ReadOnlySpan<Point2d> points = [obstacle.A, obstacle.B, obstacle.C, obstacle.D];
        Span<Vector2d> edges = stackalloc Vector2d[4];
        Span<double> edgeLengths = stackalloc double[4];
        for (var i = 0; i < points.Length; i++)
        {
            if (!IsBounded(points[i]))
                return false;
            edges[i] = points[(i + 1) % 4].OffsetFrom(points[i]);
            edgeLengths[i] = edges[i].Length;
            if (edgeLengths[i] <= MinimumLength)
                return false;
        }
        var sign = Math.Sign(edges[0].Cross(edges[1]));
        for (var i = 0; i < edges.Length; i++)
        {
            var next = (i + 1) % 4;
            if (sign * edges[i].Cross(edges[next]) <= AngularTolerance * edgeLengths[i] * edgeLengths[next])
                return false;
        }

        double lower = 0, upper = 1;
        for (var i = 0; i < edges.Length; i++)
        {
            var constant = sign * edges[i].Cross(start.OffsetFrom(points[i])) + margin * edgeLengths[i];
            var slope = sign * edges[i].Cross(delta);
            if (Math.Abs(slope) <= AngularTolerance * edgeLengths[i] * length)
            {
                if (constant < 0)
                    return true;
            }
            else if (slope > 0)
                lower = Math.Max(lower, -constant / slope);
            else
                upper = Math.Min(upper, -constant / slope);
            if (lower >= upper)
                return true;
        }
        exclusions.Add((lower, upper));
        return true;
    }

    private static bool IsBounded(Point2d point) =>
        Math.Abs(point.X) <= CoordinateLimit && Math.Abs(point.Y) <= CoordinateLimit;
}
