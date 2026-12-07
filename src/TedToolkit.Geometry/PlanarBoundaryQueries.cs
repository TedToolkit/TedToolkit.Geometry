// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore/src/line_split.rs and solidcore/src/geom/footprint.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>A polygonal footprint with an outer boundary and optional holes.</summary>
/// <param name="Outer">The cyclic outer vertices.</param>
/// <param name="Holes">The cyclic vertices of each hole.</param>
public readonly record struct PolygonFootprint2d(ImmutableArray<Point2d> Outer, ImmutableArray<ImmutableArray<Point2d>> Holes = default);

/// <summary>Queries sampled paths and polygonal boundaries in the plane.</summary>
public static class PlanarBoundaryQueries
{
    /// <summary>Finds where points within a distance tolerance split the interior of a line segment.</summary>
    /// <param name="start">The point at parameter zero.</param>
    /// <param name="end">The point at parameter one.</param>
    /// <param name="points">The candidate points to project.</param>
    /// <param name="tolerance">The distance from the line, from either end, and between duplicate cuts.</param>
    /// <returns>The unique normalized cut parameters in ascending order.</returns>
    public static ImmutableArray<double> GetSplitParameters(Point2d start, Point2d end, ReadOnlySpan<Point2d> points, double tolerance)
    {
        var direction = end.OffsetFrom(start);
        var length = double.Hypot(direction.X, direction.Y);
        if (!double.IsFinite(length) || !double.IsFinite(tolerance) || length <= tolerance)
            return [];
        var candidates = new List<double>();
        foreach (var point in points)
        {
            var relative = point.OffsetFrom(start);
            var t = relative.Dot(direction) / (length * length);
            if (t * length > tolerance && (1 - t) * length > tolerance && Math.Abs(relative.Cross(direction)) <= tolerance * length)
                candidates.Add(t);
        }
        candidates.Sort();
        var result = ImmutableArray.CreateBuilder<double>(candidates.Count);
        foreach (var t in candidates)
            if (result.Count == 0 || (t - result[^1]) * length > tolerance)
                result.Add(t);
        return result.ToImmutable();
    }

    /// <summary>Determines whether a path runs inside at least one polygonal footprint.</summary>
    /// <param name="path">The consecutive sample positions. One position tests its clearance from the boundary.</param>
    /// <param name="regions">The polygonal regions. Their loops close back to the first vertex.</param>
    /// <param name="margin">The distance for a point or an interior piece to clear all outline edges.</param>
    /// <returns>True for a path with sufficient interior clearance or a complete crossing of a narrow region.</returns>
    /// <remarks>An entry and an exit must bracket a narrow crossing. For a closed path, a run can cross its start point.</remarks>
    public static bool PathRunsInside(ReadOnlySpan<Point2d> path, ReadOnlySpan<PolygonFootprint2d> regions, double margin)
    {
        if (path.IsEmpty || regions.IsEmpty)
            return false;
        var polygons = new (PlanarBoundarySegment[] Outer, PlanarBoundarySegment[][] Holes)[regions.Length];
        List<PlanarBoundarySegment> outline = [];
        for (var i = 0; i < regions.Length; i++)
        {
            var region = regions[i];
            var outer = ReadEdges(region.Outer);
            PlanarBoundarySegment[][] holes = region.Holes.IsDefaultOrEmpty ? [] : region.Holes.Select(ReadEdges).ToArray();
            polygons[i] = (outer, holes);
            outline.AddRange(outer);
            foreach (var hole in holes)
                outline.AddRange(hole);
        }
        if (path.Length == 1)
            return Held(path[0]) && Clearance(path[0]) > margin;

        List<(PlanarBoundarySegment Edge, bool Inside)> pieces = [];
        List<double> cuts = new(2 * outline.Count + 2);
        for (var i = 1; i < path.Length; i++)
        {
            var start = path[i - 1];
            var direction = path[i].OffsetFrom(start);
            var lengthSquared = direction.LengthSquared;
            cuts.Clear();
            cuts.Add(0);
            cuts.Add(1);
            foreach (var edge in outline)
            {
                var side = edge.End.OffsetFrom(edge.Start);
                var offset = edge.Start.OffsetFrom(start);
                var determinant = direction.Cross(side);
                // These cuts include the projected corner stations and the intersections of the two support lines.
                if (determinant != 0)
                    AddCut(offset.Cross(side) / determinant);
                if (lengthSquared > 0)
                    AddCut(offset.Dot(direction) / lengthSquared);
            }
            cuts.Sort();
            for (var j = 1; j < cuts.Count; j++)
            {
                var a = start.Along(direction, cuts[j - 1]);
                var b = start.Along(direction, cuts[j]);
                var middle = new Point2d((a.X + b.X) * .5, (a.Y + b.Y) * .5);
                var inside = Held(middle);
                if (inside && Clearance(middle) > margin)
                    return true;
                pieces.Add((new(a, b), inside));
            }
        }

        var closed = path[0].DistanceTo(path[^1]) <= margin;
        var firstOutside = closed ? pieces.FindIndex(static piece => !piece.Inside) : 0;
        if (firstOutside < 0)
            return false;
        var hasEnteredFromOutside = closed;
        List<PlanarBoundarySegment> run = [];
        for (var i = 0; i < pieces.Count; i++)
        {
            var (edge, inside) = pieces[(firstOutside + i) % pieces.Count];
            if (inside)
                run.Add(edge);
            else
            {
                if (hasEnteredFromOutside && Crosses())
                    return true;
                run.Clear();
                hasEnteredFromOutside = true;
            }
        }
        return closed && Crosses();

        void AddCut(double t)
        {
            if (t is >= 0 and <= 1)
                cuts.Add(t);
        }

        bool Held(Point2d point)
        {
            foreach (var (outer, holes) in polygons)
                if (Contains(outer, point) && !holes.Any(hole => Contains(hole, point)))
                    return true;
            return false;
        }

        double Clearance(Point2d point)
        {
            var distance = double.PositiveInfinity;
            foreach (var edge in outline)
            {
                var candidate = edge.DistanceTo(point);
                if (candidate < distance)
                    distance = candidate;
            }
            return distance;
        }

        bool Crosses()
        {
            var length = run.Sum(static edge => edge.Start.DistanceTo(edge.End));
            var remaining = length * .5;
            foreach (var edge in run)
            {
                var step = edge.Start.DistanceTo(edge.End);
                if (remaining <= step)
                {
                    var middle = step > 0 ? edge.Start.Along(edge.End.OffsetFrom(edge.Start), remaining / step) : edge.Start;
                    return Held(middle) && Clearance(middle) > Math.Max(length / 4, 1e-9);
                }
                remaining -= step;
            }
            return false;
        }
    }

    private static PlanarBoundarySegment[] ReadEdges(ImmutableArray<Point2d> loop)
    {
        if (loop.IsDefaultOrEmpty)
            return [];
        var edges = new PlanarBoundarySegment[loop.Length];
        for (var i = 0; i < edges.Length; i++)
            edges[i] = new(loop[i], loop[(i + 1) % loop.Length]);
        return edges;
    }

    private static bool Contains(PlanarBoundarySegment[] edges, Point2d point)
    {
        var inside = false;
        foreach (var (a, b) in edges)
            if ((a.Y > point.Y) != (b.Y > point.Y) && point.X < a.X + (point.Y - a.Y) / (b.Y - a.Y) * (b.X - a.X))
                inside = !inside;
        return inside;
    }

}

internal readonly record struct PlanarBoundarySegment(Point2d Start, Point2d End)
{
    internal double DistanceTo(Point2d point)
    {
        var direction = End.OffsetFrom(Start);
        var squared = direction.LengthSquared;
        // Measure to the projected point, including its coordinate rounding when the contact radius is zero.
        var t = squared > 0 ? Math.Clamp(point.OffsetFrom(Start).Dot(direction) / squared, 0, 1) : 0;
        return Start.Along(direction, t).DistanceTo(point);
    }

    internal double DistanceTo(PlanarBoundarySegment other)
    {
        var direction = End.OffsetFrom(Start);
        var against = other.End.OffsetFrom(other.Start);
        if (Opposite(direction.Cross(other.Start.OffsetFrom(Start)), direction.Cross(other.End.OffsetFrom(Start))) &&
            Opposite(against.Cross(Start.OffsetFrom(other.Start)), against.Cross(End.OffsetFrom(other.Start))))
            return 0;
        return Math.Min(Math.Min(DistanceTo(other.Start), DistanceTo(other.End)),
            Math.Min(other.DistanceTo(Start), other.DistanceTo(End)));

        static bool Opposite(double a, double b) => a > 0 && b < 0 || a < 0 && b > 0;
    }
}
