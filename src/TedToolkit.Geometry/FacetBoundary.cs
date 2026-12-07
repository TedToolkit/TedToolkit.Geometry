// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's faceted_exchange/boundary.rs. See NOTICE.

namespace TedToolkit.Geometry;

internal static class FacetBoundary
{
    private readonly record struct Edge(int Ring, int Start, int End, Point3d A, Point3d B);

    // Callers supply finite points and a positive, finite tolerance.
    internal static int[] GetCoincidentVertices(ReadOnlySpan<Point3d> points, double tolerance)
    {
        var cells = new Dictionary<(long X, long Y, long Z), List<int>>();
        var parents = new int[points.Length];
        var toleranceSquared = tolerance * tolerance;
        for (var i = 0; i < points.Length; i++)
        {
            parents[i] = i;
            var here = GetCell(points[i], tolerance);
            foreach (var near in GetAdjacentCells(here))
            {
                if (!cells.TryGetValue(near, out var neighbors))
                    continue;
                foreach (var j in neighbors)
                {
                    if (points[i].OffsetFrom(points[j]).LengthSquared <= toleranceSquared)
                    {
                        var first = FindRoot(parents, i);
                        var second = FindRoot(parents, j);
                        parents[Math.Max(first, second)] = Math.Min(first, second);
                    }
                }
            }
            AddToCell(cells, here, i);
        }
        for (var i = 0; i < parents.Length; i++)
            parents[i] = FindRoot(parents, i);
        return parents;
    }

    private static int FindRoot(int[] parents, int at)
    {
        while (parents[at] != at)
        {
            parents[at] = parents[parents[at]];
            at = parents[at];
        }
        return at;
    }

    internal static bool AreRingsResolvable(ReadOnlySpan<Point3d> points, IReadOnlyList<uint[]> rings, double precision)
    {
        if (!(precision > 0 && double.IsFinite(precision)))
            return false;
        var edges = new List<Edge>();
        for (var ring = 0; ring < rings.Count; ring++)
        {
            var distinct = new List<Point3d>();
            foreach (var id in rings[ring])
            {
                if (id >= points.Length || !points[(int)id].IsFinite)
                    return false;
                var point = points[(int)id];
                if (distinct.Count == 0 || Distance(point, distinct[^1]) >= precision)
                    distinct.Add(point);
            }
            while (distinct.Count > 1 && Distance(distinct[0], distinct[^1]) < precision)
                distinct.RemoveAt(distinct.Count - 1);
            if (distinct.Count < 3)
                return false;
            for (var start = 0; start < distinct.Count; start++)
            {
                var end = (start + 1) % distinct.Count;
                edges.Add(new(ring, start, end, distinct[start], distinct[end]));
            }
        }
        if (edges.Count == 0)
            return false;

        var width = Math.Max(2 * edges.Sum(static edge => Distance(edge.A, edge.B)) / edges.Count, 2 * precision);
        if (!double.IsFinite(width))
            return false;
        var cells = new Dictionary<(long X, long Y, long Z), List<Edge>>();
        foreach (var edge in edges)
        {
            var steps = Math.Clamp(int.CreateSaturating(Math.Ceiling(2 * Distance(edge.A, edge.B) / width)), 1, edges.Count);
            (long X, long Y, long Z)? previous = null;
            var chord = edge.B.OffsetFrom(edge.A);
            // Consecutive samples are at most half a cell apart. A vertex near the edge can find it in a neighboring cell.
            for (var i = 0; i <= steps; i++)
            {
                var here = GetCell(edge.A.Along(chord, (double)i / steps), width);
                if (here != previous)
                    AddToCell(cells, here, edge);
                previous = here;
            }
        }
        foreach (var edge in edges)
        {
            foreach (var near in GetAdjacentCells(GetCell(edge.A, width)))
            {
                if (!cells.TryGetValue(near, out var neighbors))
                    continue;
                foreach (var other in neighbors)
                {
                    if (other.Ring == edge.Ring && (other.Start == edge.Start || other.End == edge.Start))
                        continue;
                    if (!(DistanceToSegment(other.A, other.B, edge.A) >= precision))
                        return false;
                }
            }
        }
        return true;
    }

    private static double Distance(Point3d first, Point3d second) =>
        Math.Sqrt(first.OffsetFrom(second).LengthSquared);

    private static double DistanceToSegment(Point3d start, Point3d end, Point3d point)
    {
        // The upstream boundary query treats a line below its effective-zero length as its start.
        const double effectiveZeroSquared = 1e-24;
        var chord = end.OffsetFrom(start);
        var lengthSquared = chord.LengthSquared;
        var parameter = lengthSquared < effectiveZeroSquared ? 0 : point.OffsetFrom(start).Dot(chord) / lengthSquared;
        return Distance(start.Along(chord, Math.Clamp(parameter, 0, 1)), point);
    }

    private static (long X, long Y, long Z) GetCell(Point3d point, double width) =>
        (long.CreateSaturating(Math.Floor(point.X / width)), long.CreateSaturating(Math.Floor(point.Y / width)),
            long.CreateSaturating(Math.Floor(point.Z / width)));

    private static IEnumerable<(long X, long Y, long Z)> GetAdjacentCells((long X, long Y, long Z) cell)
    {
        var (x, y, z) = cell;
        for (var dx = FirstStep(x); dx <= LastStep(x); dx++)
        for (var dy = FirstStep(y); dy <= LastStep(y); dy++)
        for (var dz = FirstStep(z); dz <= LastStep(z); dz++)
            yield return (x + dx, y + dy, z + dz);

        static int FirstStep(long coordinate) => coordinate == long.MinValue ? 0 : -1;
        static int LastStep(long coordinate) => coordinate == long.MaxValue ? 0 : 1;
    }

    private static void AddToCell<T>(Dictionary<(long X, long Y, long Z), List<T>> cells,
        (long X, long Y, long Z) position, T value)
    {
        if (!cells.TryGetValue(position, out var contents))
        {
            contents = [];
            cells.Add(position, contents);
        }
        contents.Add(value);
    }
}
