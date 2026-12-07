// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts open-edge repair in SolidCore's faceted_exchange/mend.rs. See NOTICE.

namespace TedToolkit.Geometry;

internal static partial class FacetMeshRepair
{
    private const double Same = .001;
    private const double OnEdge = .02;

    private readonly record struct Cell(long X, long Y, long Z)
    {
        internal static Cell At(Point3d point, double scale) =>
            new(Index(point.X / scale), Index(point.Y / scale), Index(point.Z / scale));

        internal Cell Shift(int x, int y, int z) => new(ShiftAxis(X, x), ShiftAxis(Y, y), ShiftAxis(Z, z));

        private static long ShiftAxis(long axis, int difference) =>
            axis == long.MinValue && difference < 0 || axis == long.MaxValue && difference > 0 ? axis : axis + difference;

        private static long Index(double coordinate) => long.CreateSaturating(Math.Floor(coordinate));
    }

    internal static void RepairEdges(Point3d[] points, List<(uint A, uint B, uint C)> triangles, List<uint> parts)
    {
        WeldOpen(points, triangles, parts);
        for (var pass = 0; pass < 6; pass++)
        {
            if (!SplitAtCorners(points, triangles, parts))
                break;
        }
        var originalCount = triangles.Count;
        FillTriangles(triangles);
        if (triangles.Count == originalCount)
            return;
        var fallbackOwner = parts.Count > 0 ? parts[^1] : 0;
        while (parts.Count < triangles.Count)
            parts.Add(fallbackOwner);

        var seen = triangles.Take(originalCount).Select(SortCorners).ToHashSet();
        var at = originalCount;
        while (at < triangles.Count)
        {
            if (seen.Add(SortCorners(triangles[at])))
                at++;
            else
                RemoveAtSwap(triangles, parts, at);
        }
    }

    private static Dictionary<(uint, uint), int> CountUses(List<(uint A, uint B, uint C)> triangles)
    {
        var edges = new Dictionary<(uint, uint), int>();
        foreach (var (a, b, c) in triangles)
        {
            Count(a, b);
            Count(b, c);
            Count(c, a);
        }
        return edges;

        void Count(uint a, uint b)
        {
            var key = Key(a, b);
            edges[key] = edges.GetValueOrDefault(key) + 1;
        }
    }

    private static uint[] OpenCorners(Dictionary<(uint, uint), int> edges)
    {
        var corners = new SortedSet<uint>();
        foreach (var ((a, b), count) in edges)
        {
            if (count != 1)
                continue;
            corners.Add(a);
            corners.Add(b);
        }
        return corners.ToArray();
    }

    private static void WeldOpen(Point3d[] points, List<(uint A, uint B, uint C)> triangles, List<uint> parts)
    {
        var corners = OpenCorners(CountUses(triangles));
        var cells = new Dictionary<Cell, List<uint>>();
        var weld = new Dictionary<uint, uint>();
        foreach (var id in corners)
        {
            var point = points[id];
            var cell = Cell.At(point, OnEdge);
            if (Find(point, cell) is { } retained)
                weld.Add(id, retained);
            else
                Save(cells, cell, id);
        }
        if (weld.Count == 0)
            return;
        var at = 0;
        while (at < triangles.Count)
        {
            var (a, b, c) = triangles[at];
            (a, b, c) = (weld.GetValueOrDefault(a, a), weld.GetValueOrDefault(b, b), weld.GetValueOrDefault(c, c));
            if (a == b || b == c || c == a)
                RemoveAtSwap(triangles, parts, at);
            else
                triangles[at++] = (a, b, c);
        }

        uint? Find(Point3d point, Cell cell)
        {
            for (var x = -1; x <= 1; x++)
            for (var y = -1; y <= 1; y++)
            for (var z = -1; z <= 1; z++)
            {
                if (!cells.TryGetValue(cell.Shift(x, y, z), out var values))
                    continue;
                foreach (var candidate in values)
                {
                    if (points[candidate].OffsetFrom(point).LengthSquared <= OnEdge * OnEdge)
                        return candidate;
                }
            }
            return null;
        }
    }

    private static void FillTriangles(List<(uint A, uint B, uint C)> triangles)
    {
        var uses = CountUses(triangles);
        var onward = new SortedDictionary<uint, List<uint>>();
        foreach (var (a, b, c) in triangles)
        {
            Add(a, b);
            Add(b, c);
            Add(c, a);
        }
        foreach (var (start, next) in onward)
        foreach (var middle in next)
        {
            if (middle <= start || !onward.TryGetValue(middle, out var last))
                continue;
            foreach (var end in last)
            {
                if (end > start && end != middle && onward.TryGetValue(end, out var close) && close.Contains(start))
                    triangles.Add((start, middle, end));
            }
        }

        void Add(uint a, uint b)
        {
            if (uses.GetValueOrDefault(Key(a, b)) != 1)
                return;
            if (!onward.TryGetValue(b, out var ends))
            {
                ends = [];
                onward.Add(b, ends);
            }
            ends.Add(a);
        }
    }

    private static void Save(Dictionary<Cell, List<uint>> grid, Cell key, uint corner)
    {
        if (!grid.TryGetValue(key, out var cells))
        {
            cells = [];
            grid.Add(key, cells);
        }
        cells.Add(corner);
    }

    private static (uint Low, uint High) Key(uint a, uint b) => a <= b ? (a, b) : (b, a);

    private static (uint A, uint B, uint C) SortCorners((uint A, uint B, uint C) triangle)
    {
        var (a, b, c) = triangle;
        if (a > b)
            (a, b) = (b, a);
        if (b > c)
            (b, c) = (c, b);
        if (a > b)
            (a, b) = (b, a);
        return (a, b, c);
    }

    private static void RemoveAtSwap(List<(uint A, uint B, uint C)> triangles, List<uint> parts, int index)
    {
        triangles[index] = triangles[^1];
        triangles.RemoveAt(triangles.Count - 1);
        parts[index] = parts[^1];
        parts.RemoveAt(parts.Count - 1);
    }
}
