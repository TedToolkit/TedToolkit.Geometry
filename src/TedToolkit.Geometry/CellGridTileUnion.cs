// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts union_tiles in SolidCore's cell_grid/region.rs.

namespace TedToolkit.Geometry;

internal static class CellGridTileUnion
{
    private const double KeyTolerance = 1e-9;
    private readonly record struct Key(long X, long Y) : IComparable<Key>
    {
        public int CompareTo(Key other) => X == other.X ? Y.CompareTo(other.Y) : X.CompareTo(other.X);
    }

    internal static List<Point2d[]>? Build(IReadOnlyList<Point2d[]> tiles)
    {
        var points = tiles.SelectMany(tile => tile).ToArray();
        var edges = new Dictionary<(Key Start, Key End), Point2d>();
        var order = new List<(Key Start, Key End)>();
        foreach (var tile in tiles)
        {
            for (var i = 0; i < tile.Length; i++)
            {
                var a = tile[i];
                var b = tile[CellGridSnapGeometry.Next(i, tile.Length)];
                var d = b.OffsetFrom(a);
                var lengthSquared = d.LengthSquared;
                if (!(lengthSquared > 0))
                    continue;
                var length = Math.Sqrt(lengthSquared);
                var intermediate = new List<(double Fraction, Point2d Point)>();
                // Split at T-junctions before canceling oppositely directed edges.
                foreach (var point in points)
                {
                    var offset = point.OffsetFrom(a);
                    var fraction = offset.Dot(d) / lengthSquared;
                    if (fraction is > 1e-9 and < 1 - 1e-9 && Math.Abs(d.Cross(offset)) / length < 10 * KeyTolerance)
                        intermediate.Add((fraction, point));
                }
                var start = a;
                foreach (var (_, end) in intermediate.OrderBy(p => p.Fraction))
                {
                    Add(start, end);
                    start = end;
                }
                Add(start, b);
            }
        }
        var outgoing = new SortedDictionary<Key, List<(Key End, Point2d Point)>>();
        foreach (var edge in order)
        {
            if (!edges.TryGetValue(edge, out var start))
                continue;
            if (!outgoing.TryGetValue(edge.Start, out var list))
                outgoing.Add(edge.Start, list = []);
            list.Add((edge.End, start));
        }
        var loops = new List<Point2d[]>();
        while (outgoing.Count > 0)
        {
            var start = outgoing.First().Key;
            var vertex = start;
            var loop = new List<Point2d>();
            while (outgoing.TryGetValue(vertex, out var list))
            {
                var (end, point) = list[^1];
                list.RemoveAt(list.Count - 1);
                if (list.Count == 0)
                    outgoing.Remove(vertex);
                loop.Add(point);
                vertex = end;
                if (vertex == start)
                    break;
            }
            if (vertex != start)
                return null;
            if (loop.Count < 3)
                continue;
            var corners = DropCollinear(loop);
            if (corners.Length >= 3)
                loops.Add(corners);
        }
        return loops;

        void Add(Point2d a, Point2d b)
        {
            var start = Quantize(a);
            var end = Quantize(b);
            if (start != end && !edges.Remove((end, start)))
            {
                edges[(start, end)] = a;
                order.Add((start, end));
            }
        }
    }

    private static Point2d[] DropCollinear(List<Point2d> points)
    {
        var result = new List<Point2d>(points.Count);
        for (var i = 0; i < points.Count; i++)
        {
            var previous = points[CellGridSnapGeometry.Previous(i, points.Count)];
            var here = points[i];
            var next = points[CellGridSnapGeometry.Next(i, points.Count)];
            var length = previous.DistanceTo(here) + here.DistanceTo(next);
            if (Math.Abs(here.OffsetFrom(previous).Cross(next.OffsetFrom(here))) > 1e-12 * (length * length))
                result.Add(here);
        }
        return result.ToArray();
    }

    private static Key Quantize(Point2d point) =>
        new((long)Math.Round(point.X / KeyTolerance, MidpointRounding.AwayFromZero),
            (long)Math.Round(point.Y / KeyTolerance, MidpointRounding.AwayFromZero));
}
