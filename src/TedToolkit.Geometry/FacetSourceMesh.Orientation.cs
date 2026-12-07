// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's faceted_exchange/difference.rs orientation and sliver cleanup. See NOTICE.

namespace TedToolkit.Geometry;

internal static partial class FacetSourceMesh
{
    internal static bool TryOrient(ReadOnlySpan<Point3d> points, ReadOnlySpan<(uint A, uint B, uint C)> triangles,
        out (uint A, uint B, uint C)[] oriented, bool normalizeClosedComponents = true)
    {
        oriented = [];
        foreach (var point in points)
        {
            if (!point.IsFinite)
                return false;
        }
        var uses = new Dictionary<(uint Low, uint High), List<int>>();
        for (var i = 0; i < triangles.Length; i++)
        {
            if (!TryGetTriangle(points, triangles[i], out _, out _, out _))
                return false;
            for (var side = 0; side < 3; side++)
            {
                var key = EdgeKey(ReadEdge(triangles[i], side));
                if (!uses.TryGetValue(key, out var adjacent))
                {
                    adjacent = [];
                    uses.Add(key, adjacent);
                }
                adjacent.Add(i);
            }
        }

        var result = triangles.ToArray();
        var seen = new bool[result.Length];
        var stack = new Stack<int>();
        var members = new List<int>();
        for (var seed = 0; seed < result.Length; seed++)
        {
            if (seen[seed])
                continue;
            seen[seed] = true;
            stack.Push(seed);
            members.Clear();
            var closed = true;
            while (stack.TryPop(out var current))
            {
                members.Add(current);
                for (var side = 0; side < 3; side++)
                {
                    var edge = ReadEdge(result[current], side);
                    var adjacent = uses[EdgeKey(edge)];
                    if (adjacent.Count != 2)
                    {
                        closed = false;
                        continue;
                    }
                    var next = adjacent[0] == current ? adjacent[1] : adjacent[0];
                    if (seen[next])
                        continue;
                    seen[next] = true;
                    var face = result[next];
                    if (ReadEdge(face, 0) == edge || ReadEdge(face, 1) == edge || ReadEdge(face, 2) == edge)
                        result[next] = Reverse(face);
                    stack.Push(next);
                }
            }
            if (!closed || !normalizeClosedComponents)
                continue;

            // Preserve source summation order and use a point on this component as the reference.
            members.Sort();
            var origin = points[(int)result[members[0]].A];
            var sum = 0d;
            foreach (var i in members)
            {
                var (a, b, c) = result[i];
                sum += points[(int)a].OffsetFrom(origin).Dot(points[(int)b].OffsetFrom(origin).Cross(points[(int)c].OffsetFrom(origin)));
            }
            if (sum < 0)
            {
                foreach (var i in members)
                    result[i] = Reverse(result[i]);
            }
        }
        oriented = result;
        return true;
    }

    internal static bool TryRemoveSlivers(ReadOnlySpan<Point3d> points, ReadOnlySpan<(uint A, uint B, uint C)> triangles, double minimum,
        out (uint A, uint B, uint C)[] retained)
    {
        retained = [];
        if (!(minimum >= 0 && double.IsFinite(minimum)))
            return false;
        var result = new List<(uint A, uint B, uint C)>(triangles.Length);
        foreach (var triangle in triangles)
        {
            if (!TryGetTriangle(points, triangle, out var a, out var b, out var c))
                return false;
            if (Math.Sqrt(b.OffsetFrom(a).Cross(c.OffsetFrom(a)).LengthSquared) > minimum)
                result.Add(triangle);
        }
        retained = result.ToArray();
        return true;
    }

    private static bool TryGetTriangle(ReadOnlySpan<Point3d> points, (uint A, uint B, uint C) indices,
        out Point3d a, out Point3d b, out Point3d c)
    {
        a = b = c = default;
        if (indices.A >= points.Length || indices.B >= points.Length || indices.C >= points.Length)
            return false;
        (a, b, c) = (points[(int)indices.A], points[(int)indices.B], points[(int)indices.C]);
        return true;
    }

    private static (uint From, uint To) ReadEdge((uint A, uint B, uint C) t, int side) =>
        side switch { 0 => (t.A, t.B), 1 => (t.B, t.C), _ => (t.C, t.A) };

    private static (uint Low, uint High) EdgeKey((uint From, uint To) edge) =>
        edge.From <= edge.To ? (edge.From, edge.To) : (edge.To, edge.From);

    private static (uint A, uint B, uint C) Reverse((uint A, uint B, uint C) t) => (t.A, t.C, t.B);
}
