// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts source edge-fan separation in SolidCore's faceted_exchange/mend.rs. See NOTICE.

namespace TedToolkit.Geometry;

internal static partial class FacetMeshRepair
{
    private readonly record struct EdgeFace(int Index, bool Forward);
    private readonly record struct FacetEdge((uint Low, uint High) Key, List<EdgeFace> Faces);

    private static FacetShellData Apart(IReadOnlyList<Point3d> points, IList<(uint A, uint B, uint C)> triangles,
        Func<int, uint> getOwner)
    {
        var all = new Dictionary<(uint, uint), List<EdgeFace>>();
        for (var i = 0; i < triangles.Count; i++)
        {
            var (a, b, c) = triangles[i];
            Add(i, a, b);
            Add(i, b, c);
            Add(i, c, a);
        }
        var edges = new List<FacetEdge>();
        foreach (var (edge, faces) in all)
        {
            if (faces.Count <= 2)
                edges.Add(new(edge, faces));
            else
                edges.AddRange(faces.GroupBy(face => getOwner(face.Index)).OrderBy(group => group.Key)
                    .Select(group => new FacetEdge(edge, group.ToList())));
        }
        var sorted = edges.OrderBy(edge => edge.Key).ThenBy(edge => edge.Faces[0].Index).ThenBy(edge => edge.Faces[0].Forward);
        var atEdge = sorted.ToArray();
        var sheets = Enumerable.Range(0, triangles.Count).ToArray();
        foreach (var edge in atEdge)
        {
            if (edge.Faces is [var a, var b])
                Unite(sheets, a.Index, b.Index);
        }
        for (var i = 0; i < sheets.Length; i++)
            sheets[i] = Root(sheets, i);

        var cornerParents = Enumerable.Range(0, checked(triangles.Count * 3)).ToArray();
        foreach (var edge in atEdge)
        {
            var pairs = edge.Faces.Count > 2 ? BySheet(edge.Faces) ?? AroundEdge(points, triangles, edge) : null;
            if (pairs is not null)
            {
                foreach (var (first, second) in pairs)
                    Connect(cornerParents, edge.Key, first, second);
            }
            else
            {
                for (var i = 1; i < edge.Faces.Count; i++)
                    Connect(cornerParents, edge.Key, edge.Faces[i - 1].Index, edge.Faces[i].Index);
            }
        }
        var taken = new HashSet<(ulong, ulong, ulong)>();
        var remap = new Dictionary<int, uint>();
        var positions = new List<Point3d>();
        var facesOut = new (uint A, uint B, uint C)[triangles.Count];
        for (var i = 0; i < triangles.Count; i++)
        {
            var (a, b, c) = triangles[i];
            facesOut[i] = (Output(i * 3, a), Output(i * 3 + 1, b), Output(i * 3 + 2, c));
        }
        return new(positions.ToArray(), facesOut);

        void Add(int i, uint a, uint b)
        {
            var key = Key(a, b);
            if (!all.TryGetValue(key, out var faces))
            {
                faces = [];
                all.Add(key, faces);
            }
            faces.Add(new(i, a < b));
        }

        List<(int, int)>? BySheet(List<EdgeFace> faces)
        {
            var pairs = new List<(int, int)>();
            foreach (var sheet in faces.GroupBy(face => sheets[face.Index]).OrderBy(group => group.Key))
            {
                var ordered = sheet.OrderBy(face => face.Forward).ThenBy(face => face.Index).ToArray();
                if (ordered is not [var a, var b] || a.Forward == b.Forward)
                    return null;
                pairs.Add((a.Index, b.Index));
            }
            return pairs;
        }

        void Connect(int[] parent, (uint Low, uint High) edge, int first, int second)
        {
            Unite(parent, Slot(first, edge.Low), Slot(second, edge.Low));
            Unite(parent, Slot(first, edge.High), Slot(second, edge.High));
        }

        int Slot(int triangle, uint point)
        {
            var (a, b, c) = triangles[triangle];
            var corner = a == point ? 0 : b == point ? 1 : c == point ? 2 : 0;
            return triangle * 3 + corner;
        }

        uint Output(int slot, uint corner)
        {
            var root = Root(cornerParents, slot);
            if (remap.TryGetValue(root, out var index))
                return index;
            var point = points[(int)corner];
            while (!taken.Add(Bits(point)))
            {
                // Keep exact-coordinate viewers from welding independent edge fans.
                var next = Math.BitIncrement(point.X);
                if (next == point.X)
                    break;
                point = point with { X = next };
            }
            index = (uint)positions.Count;
            positions.Add(point);
            remap.Add(root, index);
            return index;
        }
    }

    private static List<(int, int)>? AroundEdge(IReadOnlyList<Point3d> points, IList<(uint A, uint B, uint C)> triangles,
        FacetEdge edge)
    {
        var faces = edge.Faces;
        if ((faces.Count & 1) != 0 || faces.Count(face => face.Forward) * 2 != faces.Count)
            return null;
        var origin = points[(int)edge.Key.Low];
        var difference = points[(int)edge.Key.High].OffsetFrom(origin);
        var size = Math.Sqrt(difference.LengthSquared);
        if (size < 1e-12)
            return null;
        var axis = difference.Divide(size);
        if (Away(faces[0].Index) is not { } x)
            return null;
        var y = axis.Cross(x);
        const long turn = 67_108_864;
        var round = new List<(long Angle, bool Backward, int Index)>();
        foreach (var (index, forward) in faces)
        {
            if (Away(index) is not { } direction)
                return null;
            var radians = Math.Atan2(direction.Dot(y), direction.Dot(x));
            var steps = (long)Math.Round(radians / Math.Tau * turn, MidpointRounding.AwayFromZero);
            round.Add(((steps % turn + turn) % turn, !forward, index));
        }
        round.Sort();
        return InTurns(true) ?? InTurns(false);

        Vector3d? Away(int face)
        {
            var (a, b, c) = triangles[face];
            var third = OffEdge(a) ? a : OffEdge(b) ? b : c;
            if (!OffEdge(third))
                return null;
            var from = points[(int)third].OffsetFrom(origin);
            var transverse = from.Subtract(axis.Scale(from.Dot(axis)));
            var length = Math.Sqrt(transverse.LengthSquared);
            return length > 1e-12 ? transverse.Divide(length) : null;
        }

        bool OffEdge(uint corner) => corner != edge.Key.Low && corner != edge.Key.High;

        List<(int, int)>? InTurns(bool backward)
        {
            var order = new List<(bool Backward, int Index)>();
            foreach (var angularGroup in round.GroupBy(face => face.Angle))
            {
                var pending = angularGroup.ToList();
                while (pending.Count > 0)
                {
                    var first = pending.FindIndex(face => face.Backward != backward);
                    if (first < 0)
                        return null;
                    order.Add((pending[first].Backward, pending[first].Index));
                    pending.RemoveAt(first);
                    backward = !backward;
                }
            }
            if (order[0].Backward == order[^1].Backward)
                return null;
            var paired = new List<(int, int)>();
            for (var i = 0; i < order.Count; i++)
            {
                if (order[i].Backward)
                    paired.Add((order[i].Index, order[(i + 1) % order.Count].Index));
            }
            return paired;
        }
    }

    private static void Unite(int[] parent, int first, int second)
    {
        var a = Root(parent, first);
        var b = Root(parent, second);
        parent[Math.Max(a, b)] = Math.Min(a, b);
    }
}
