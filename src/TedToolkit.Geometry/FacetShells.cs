// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts exact closure and island extraction in SolidCore's faceted_exchange/mend.rs. See NOTICE.

namespace TedToolkit.Geometry;

internal readonly record struct FacetShellData(Point3d[] Points, (uint A, uint B, uint C)[] Triangles);

internal static partial class FacetShells
{
    private readonly record struct PointKey(ulong X, ulong Y, ulong Z)
    {
        internal static PointKey From(Point3d point) => new(BitConverter.DoubleToUInt64Bits(point.X + 0d),
            BitConverter.DoubleToUInt64Bits(point.Y + 0d), BitConverter.DoubleToUInt64Bits(point.Z + 0d));
    }

    internal static bool IsExactlyClosed(FacetShellData mesh)
    {
        var ids = new Dictionary<PointKey, int>();
        var edges = new Dictionary<(int First, int Second), (long Count, long Balance)>();
        foreach (var (a, b, c) in mesh.Triangles)
        {
            if (a >= mesh.Points.Length || b >= mesh.Points.Length || c >= mesh.Points.Length)
                return false;
            var (first, second, third) = (GetId(ids, mesh.Points[a]), GetId(ids, mesh.Points[b]), GetId(ids, mesh.Points[c]));
            Count(first, second);
            Count(second, third);
            Count(third, first);
        }
        return edges.Count > 0 && edges.Values.All(use => use == (2, 0));

        void Count(int from, int to)
        {
            var key = (Math.Min(from, to), Math.Max(from, to));
            var (count, balance) = edges.GetValueOrDefault(key);
            edges[key] = (count + 1, balance + (from < to ? 1 : -1));
        }
    }

    internal static FacetShellData[] GetIslands(FacetShellData mesh)
    {
        if (!IsExactlyClosed(mesh))
            return [mesh];
        var ids = new Dictionary<PointKey, int>();
        var corner = new int[mesh.Points.Length];
        for (var i = 0; i < corner.Length; i++)
            corner[i] = GetId(ids, mesh.Points[i]);
        var parent = Enumerable.Range(0, ids.Count).ToArray();
        foreach (var (a, b, c) in mesh.Triangles)
        {
            JoinRoots(parent, corner[a], corner[b]);
            JoinRoots(parent, corner[b], corner[c]);
        }

        var islands = new SortedDictionary<int, ShellBuilder>();
        foreach (var (a, b, c) in mesh.Triangles)
        {
            var group = FindRoot(parent, corner[a]);
            if (!islands.TryGetValue(group, out var builder))
            {
                builder = new ShellBuilder();
                islands.Add(group, builder);
            }
            builder.Add(mesh.Points[a], mesh.Points[b], mesh.Points[c]);
        }
        return [.. islands.Values.Select(part => part.Create())];
    }

    private static int GetId(Dictionary<PointKey, int> ids, Point3d point)
    {
        var key = PointKey.From(point);
        if (ids.TryGetValue(key, out var id))
            return id;
        id = ids.Count;
        ids.Add(key, id);
        return id;
    }

    private sealed class ShellBuilder
    {
        private readonly Dictionary<PointKey, int> _ids = [];
        private readonly List<Point3d> _points = [];
        private readonly List<(uint A, uint B, uint C)> _triangles = [];

        internal void Add(Point3d a, Point3d b, Point3d c) => _triangles.Add((AddPoint(a), AddPoint(b), AddPoint(c)));

        internal FacetShellData Create() => new(_points.ToArray(), _triangles.ToArray());

        private uint AddPoint(Point3d point)
        {
            var id = GetId(_ids, point);
            if (id == _points.Count)
                _points.Add(point);
            return (uint)id;
        }
    }
}
