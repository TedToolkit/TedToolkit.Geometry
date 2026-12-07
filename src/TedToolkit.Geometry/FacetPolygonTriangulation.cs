// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the source-face ear clipping in SolidCore's faceted_exchange/triangulate.rs. See NOTICE.

using System.Numerics;

namespace TedToolkit.Geometry;

internal static partial class FacetPolygonTriangulation
{
    private static readonly TotalOrderIeee754Comparer<double> TotalOrder = new();

    internal static (Point2d[] Points, (uint A, uint B, uint C)[] Triangles) Triangulate(
        ReadOnlySpan<Point2d> outer, IReadOnlyList<Point2d[]> holes)
    {
        var points = new List<Point2d>(outer.ToArray());
        var ring = Enumerable.Range(0, outer.Length).ToList();
        if (SignedArea(outer) < 0)
            ring.Reverse();
        var loops = new List<int[]>();
        foreach (var hole in holes)
        {
            if (hole.Length < 3)
                continue;
            var ids = Enumerable.Range(points.Count, hole.Length).ToArray();
            points.AddRange(hole);
            if (SignedArea(hole) > 0)
                Array.Reverse(ids);
            loops.Add(ids);
        }
        var ordered = loops.OrderByDescending(ids => Rightmost(points, ids), TotalOrder).ToArray();
        for (var i = 0; i < ordered.Length; i++)
            ring = JoinHole(points, ring, ordered, i);
        return (points.ToArray(), Clip(points, ring));
    }

    internal static (Point3d[] Points, (uint A, uint B, uint C)[] Triangles) Triangulate(
        ReadOnlySpan<Point3d> outer, IReadOnlyList<Point3d[]> holes)
    {
        var normal = default(Vector3d);
        for (var i = 0; i < outer.Length; i++)
        {
            var p = outer[i];
            var q = outer[(i + 1) % outer.Length];
            normal = normal.Add(new((p.Y - q.Y) * (p.Z + q.Z), (p.Z - q.Z) * (p.X + q.X), (p.X - q.X) * (p.Y + q.Y)));
        }
        var length = Math.Sqrt(normal.LengthSquared);
        if (length < 1e-12)
            return ([.. outer, .. holes.SelectMany(ring => ring)], []);
        var n = normal.Divide(length);
        var seed = Math.Abs(n.X) < .9 ? new Vector3d(1, 0, 0) : new Vector3d(0, 1, 0);
        var u = seed.Cross(n);
        u = u.Divide(Math.Sqrt(u.LengthSquared));
        var v = n.Cross(u);
        var outer2 = new Point2d[outer.Length];
        for (var i = 0; i < outer.Length; i++)
            outer2[i] = Flatten(outer[i]);
        var holes2 = holes.Select(ring => ring.Select(Flatten).ToArray()).ToArray();
        var (_, triangles) = Triangulate(outer2, holes2);
        return ([.. outer, .. holes.Where(ring => ring.Length >= 3).SelectMany(ring => ring)], triangles);

        Point2d Flatten(Point3d p)
        {
            var vector = p.OffsetFrom(default);
            return new(vector.Dot(u), vector.Dot(v));
        }
    }

    private static int[] BuildInsertion(int[] hole, int lead) => [.. hole.AsSpan(lead), .. hole.AsSpan(0, lead + 1)];

    private static List<int> JoinHole(List<Point2d> points, List<int> ring, int[][] holes, int next)
    {
        var hole = holes[next];
        var lead = 0;
        for (var i = 1; i < hole.Length; i++)
        {
            if (TotalOrder.Compare(points[hole[i]].X, points[hole[lead]].X) >= 0)
                lead = i;
        }
        var from = points[hole[lead]];
        var order = Enumerable.Range(0, ring.Count).OrderBy(i => FarSquared(from, points[ring[i]]), TotalOrder).ToArray();
        var gate = Array.FindIndex(order, i => FacesHole(points, ring, i, from) && !Blocked(points[ring[i]]));
        if (gate < 0)
            gate = Array.FindIndex(order, i => !Blocked(points[ring[i]]));
        if (ring.Count == 0)
            return [.. BuildInsertion(hole, lead)];
        var at = gate < 0 ? 0 : order[gate];
        return [.. ring.Take(at + 1), .. BuildInsertion(hole, lead), .. ring.Skip(at)];

        bool Blocked(Point2d to)
        {
            if (BridgeBlocked(points, ring, from, to))
                return true;
            for (var i = next; i < holes.Length; i++)
            {
                if (BridgeBlocked(points, holes[i], from, to))
                    return true;
            }
            return false;
        }
    }

    private static bool BridgeBlocked(List<Point2d> points, IReadOnlyList<int> ring, Point2d from, Point2d to)
    {
        var length = FarSquared(from, to);
        for (var i = 0; i < ring.Count; i++)
        {
            var at = points[ring[i]];
            var next = points[ring[(i + 1) % ring.Count]];
            if (SegmentsCross(from, to, at, next))
                return true;
            var along = (at.X - from.X) * (to.X - from.X) + (at.Y - from.Y) * (to.Y - from.Y);
            if (!Same(at, from) && !Same(at, to) && along > 0 && along < length && Math.Abs(Turn(from, to, at)) <= 1e-9 * length)
                return true;
        }
        return false;
    }

    private static bool FacesHole(List<Point2d> points, List<int> ring, int i, Point2d from)
    {
        var (before, here, after) = (points[ring[Before(i, ring.Count)]], points[ring[i]], points[ring[After(i, ring.Count)]]);
        return Turn(before, here, after) > 0
            ? Turn(here, from, after) <= 0 && Turn(here, before, from) <= 0
            : Turn(here, from, before) > 0 || Turn(here, after, from) > 0;
    }

    private static bool SegmentsCross(Point2d a, Point2d b, Point2d c, Point2d d) =>
        !Same(a, c) && !Same(a, d) && !Same(b, c) && !Same(b, d) &&
        Turn(a, b, c) * Turn(a, b, d) < 0 && Turn(c, d, a) * Turn(c, d, b) < 0;

    internal static double SignedArea(ReadOnlySpan<Point2d> ring)
    {
        var area = 0d;
        for (var i = 0; i < ring.Length; i++)
        {
            var p = ring[i];
            var q = ring[(i + 1) % ring.Length];
            area += p.X * q.Y - q.X * p.Y;
        }
        return .5 * area;
    }

    private static double Rightmost(List<Point2d> points, int[] ring)
    {
        var x = double.MinValue;
        foreach (var id in ring)
            x = double.MaxNumber(x, points[id].X);
        return x;
    }

    private static double Turn(Point2d a, Point2d b, Point2d c) =>
        (b.X - a.X) * (c.Y - a.Y) - (b.Y - a.Y) * (c.X - a.X);

    private static double FarSquared(Point2d a, Point2d b)
    {
        var (x, y) = (b.X - a.X, b.Y - a.Y);
        return x * x + y * y;
    }

    private static bool Same(Point2d a, Point2d b) => a.X == b.X && a.Y == b.Y;

    private static int Before(int at, int count) => at == 0 ? count - 1 : at - 1;

    private static int After(int at, int count) => at + 1 == count ? 0 : at + 1;
}
