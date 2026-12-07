// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts coincident source-face settlement in SolidCore's faceted_exchange/mend.rs. See NOTICE.

namespace TedToolkit.Geometry;

internal static partial class FacetMeshRepair
{
    private enum DuplicateFaceRule { KeepOne, Cancel, Meet, Leave }

    private static (List<int> Kept, List<(int First, int Second)> Met) WithoutDoubles(
        IReadOnlyList<Point3d> points, IList<(uint A, uint B, uint C)> triangles, IList<uint> parts,
        Func<IReadOnlyList<int>, DuplicateFaceRule> decide)
    {
        var keep = new bool[triangles.Count];
        Array.Fill(keep, true);
        var met = new List<(int First, int Second)>();
        var normals = triangles.Select(triangle => FaceNormal(points, triangle)).ToArray();
        var single = Enumerable.Range(0, triangles.Count).Select(i => new[] { i }).ToArray();
        Settle(single);
        Settle(FlatFaces(triangles, parts, keep, normals));
        return (Enumerable.Range(0, triangles.Count).Where(i => keep[i]).ToList(), met);

        void Settle(int[][] faces)
        {
            var groups = new Dictionary<(uint, uint)[], List<int>>(SequenceComparer<(uint, uint)>.Instance);
            for (var i = 0; i < faces.Length; i++)
            {
                var outline = Outline(triangles, faces[i]);
                if (!groups.TryGetValue(outline, out var group))
                {
                    group = [];
                    groups.Add(outline, group);
                }
                group.Add(i);
            }
            foreach (var group in groups.Values.Where(g => g.Count > 1).OrderBy(g => g[0]))
            {
                if (normals[faces[group[0]][0]] is not { } normal)
                    continue;
                var referenceTriangles = group.Select(face => faces[face][0]).ToArray();
                var rule = decide(referenceTriangles);
                if (rule == DuplicateFaceRule.Leave)
                    continue;
                var forward = new List<int>();
                var backward = new List<int>();
                foreach (var face in group)
                    (normals[faces[face][0]] is { } candidate && candidate.Dot(normal) > 0 ? forward : backward).Add(face);
                if (rule != DuplicateFaceRule.KeepOne)
                {
                    while (forward.Count > 0 && backward.Count > 0)
                    {
                        var (first, second) = (forward[^1], backward[^1]);
                        Drop(first);
                        Drop(second);
                        met.Add((faces[first][0], faces[second][0]));
                        forward.RemoveAt(forward.Count - 1);
                        backward.RemoveAt(backward.Count - 1);
                    }
                }
                if (rule != DuplicateFaceRule.Meet)
                {
                    foreach (var face in forward.Concat(backward).Skip(1))
                        Drop(face);
                }
            }

            void Drop(int face)
            {
                foreach (var index in faces[face])
                    keep[index] = false;
            }
        }
    }

    private static int[][] FlatFaces(IList<(uint A, uint B, uint C)> triangles, IList<uint> parts,
        bool[] keep, Vector3d?[] normals)
    {
        var around = new Dictionary<(uint Owner, uint Low, uint High), List<(int Triangle, bool Forward)>>();
        for (var i = 0; i < triangles.Count; i++)
        {
            if (!keep[i])
                continue;
            var (a, b, c) = triangles[i];
            Add(i, a, b);
            Add(i, b, c);
            Add(i, c, a);
        }
        var parent = Enumerable.Range(0, triangles.Count).ToArray();
        foreach (var edges in around.Values)
        {
            if (edges is not [var first, var second] || first.Forward == second.Forward)
                continue;
            if (normals[first.Triangle] is { } a && normals[second.Triangle] is { } b && a.Dot(b) > 1 - 1e-9)
            {
                var left = Root(parent, first.Triangle);
                var right = Root(parent, second.Triangle);
                parent[left] = right;
            }
        }
        return Enumerable.Range(0, triangles.Count).Where(i => keep[i]).GroupBy(i => Root(parent, i))
            .Where(group => group.Count() > 1).Select(group => group.ToArray()).OrderBy(group => group[0]).ToArray();

        void Add(int i, uint a, uint b)
        {
            var (low, high) = Key(a, b);
            var key = (parts[i], low, high);
            if (!around.TryGetValue(key, out var ring))
            {
                ring = [];
                around.Add(key, ring);
            }
            ring.Add((i, a < b));
        }
    }

    private static (uint, uint)[] Outline(IList<(uint A, uint B, uint C)> triangles, int[] face)
    {
        var edges = new Dictionary<(uint, uint), int>();
        foreach (var i in face)
        {
            var (a, b, c) = triangles[i];
            Add(a, b);
            Add(b, c);
            Add(c, a);
        }
        return edges.Where(edge => edge.Value == 1).Select(edge => edge.Key).Order().ToArray();

        void Add(uint from, uint to)
        {
            var key = Key(from, to);
            edges[key] = edges.GetValueOrDefault(key) + 1;
        }
    }

    private static Vector3d? FaceNormal(IReadOnlyList<Point3d> points, (uint A, uint B, uint C) triangle)
    {
        var (a, b, c) = (points[(int)triangle.A], points[(int)triangle.B], points[(int)triangle.C]);
        var vector = b.OffsetFrom(a).Cross(c.OffsetFrom(a));
        var length = Math.Sqrt(vector.LengthSquared);
        return length > 1e-9 ? vector.Divide(length) : null;
    }

    private static int Root(int[] parent, int i)
    {
        while (parent[i] != i)
        {
            parent[i] = parent[parent[i]];
            i = parent[i];
        }
        return i;
    }

    private sealed class SequenceComparer<T> : IEqualityComparer<T[]> where T : IEquatable<T>
    {
        internal static readonly SequenceComparer<T> Instance = new();

        public bool Equals(T[]? a, T[]? b) => a.AsSpan().SequenceEqual(b.AsSpan());

        public int GetHashCode(T[] value)
        {
            var code = new HashCode();
            foreach (var edge in value)
                code.Add(edge);
            return code.ToHashCode();
        }
    }
}
