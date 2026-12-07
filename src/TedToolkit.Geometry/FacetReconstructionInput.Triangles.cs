// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts collinear sliver resolution in SolidCore's mesh_reconstruction/mod.rs. See NOTICE.

namespace TedToolkit.Geometry;

internal static partial class FacetReconstructionInput
{
    private static FacetReconstructionRefusal FilterTriangles((uint A, uint B, uint C)[] triangles, uint[] remap,
        List<Point3d> positions, out List<(uint A, uint B, uint C)> kept)
    {
        kept = [];
        var slivers = new List<(uint A, uint B, uint Middle)>();
        foreach (var (ia, ib, ic) in triangles)
        {
            if (ia >= remap.Length || ib >= remap.Length || ic >= remap.Length)
                return FacetReconstructionRefusal.MissingVertex;
            var (a, b, c) = (remap[ia], remap[ib], remap[ic]);
            var (pa, pb, pc) = (positions[(int)a], positions[(int)b], positions[(int)c]);
            var ab = pb.OffsetFrom(pa);
            var ac = pc.OffsetFrom(pa);
            var size = Math.Sqrt(ab.Cross(ac).LengthSquared);
            if (size > 1e-9 && double.IsFinite(size))
            {
                kept.Add((a, b, c));
                continue;
            }
            if (a == b || b == c || c == a)
                continue;
            var best = (Length: Math.Sqrt(ab.LengthSquared), A: a, B: b, Middle: c);
            var bc = Math.Sqrt(pc.OffsetFrom(pb).LengthSquared);
            if (bc >= best.Length)
                best = (bc, b, c, a);
            var ca = Math.Sqrt(ac.LengthSquared);
            if (ca >= best.Length)
                best = (ca, c, a, b);
            slivers.Add((best.A, best.B, best.Middle));
        }
        SplitSliverNeighbors(kept, slivers);
        return kept.Count > 0 ? FacetReconstructionRefusal.None : FacetReconstructionRefusal.EmptySurface;
    }

    private static void SplitSliverNeighbors(List<(uint A, uint B, uint C)> kept, List<(uint A, uint B, uint Middle)> slivers)
    {
        var users = new Dictionary<(uint, uint), List<int>>();
        for (var i = 0; i < kept.Count; i++)
            Add(kept[i], i);
        foreach (var (a, b, middle) in slivers)
        {
            var edge = EdgeKey(a, b);
            if (!users.TryGetValue(edge, out var incidences) || incidences is not [var index])
                continue;
            var original = kept[index];
            var (x, y, z) = original;
            if (EdgeKey(x, y) != edge)
                (x, y, z) = EdgeKey(y, z) == edge ? (y, z, x) : (z, x, y);
            if (EdgeKey(x, y) != edge)
                continue;
            var (u, v, w) = original;
            users[EdgeKey(u, v)].RemoveAll(i => i == index);
            users[EdgeKey(v, w)].RemoveAll(i => i == index);
            users[EdgeKey(w, u)].RemoveAll(i => i == index);
            var left = (x, middle, z);
            var right = (middle, y, z);
            var added = kept.Count;
            kept[index] = left;
            kept.Add(right);
            Add(left, index);
            Add(right, added);
        }

        void Add((uint A, uint B, uint C) triangle, int index)
        {
            Register(triangle.A, triangle.B);
            Register(triangle.B, triangle.C);
            Register(triangle.C, triangle.A);

            void Register(uint a, uint b)
            {
                var key = EdgeKey(a, b);
                if (!users.TryGetValue(key, out var adjacent))
                {
                    adjacent = [];
                    users.Add(key, adjacent);
                }
                adjacent.Add(index);
            }
        }
    }

    private static FacetShellData Compact(List<Point3d> positions, List<(uint A, uint B, uint C)> triangles)
    {
        var used = new uint[positions.Count];
        Array.Fill(used, uint.MaxValue);
        var output = new List<Point3d>();
        var faces = new (uint A, uint B, uint C)[triangles.Count];
        for (var i = 0; i < faces.Length; i++)
        {
            var (a, b, c) = triangles[i];
            faces[i] = (Keep(a), Keep(b), Keep(c));
        }
        return new(output.ToArray(), faces);

        uint Keep(uint id)
        {
            if (used[id] != uint.MaxValue)
                return used[id];
            var compact = (uint)output.Count;
            used[id] = compact;
            output.Add(positions[(int)id]);
            return compact;
        }
    }
}
