// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the outside-vote fallback in SolidCore's faceted_exchange/mend.rs. See NOTICE.

namespace TedToolkit.Geometry;

internal static partial class FacetMeshRepair
{
    private static readonly Vector3d[] VoteDirections =
    [
        new(.371_390_7, .557_086_0, .742_781_4),
        new(-.666_666_7, .333_333_3, .666_666_7),
        new(.267_261_2, -.801_783_7, .534_522_5),
    ];

    private static bool TurnOutward(IReadOnlyList<Point3d> points, List<(uint A, uint B, uint C)> triangles)
    {
        if (triangles.Count > 40_000)
            return false;
        var neighbors = new Dictionary<(uint, uint), List<EdgeFace>>();
        for (var i = 0; i < triangles.Count; i++)
        {
            var (a, b, c) = triangles[i];
            Add(i, a, b);
            Add(i, b, c);
            Add(i, c, a);
        }
        if (neighbors.Values.Any(group => group.Count < 2))
            return false;
        var assigned = new bool[triangles.Count];
        var turn = new bool[triangles.Count];
        var sheets = new List<List<int>>();
        for (var seed = 0; seed < triangles.Count; seed++)
        {
            if (assigned[seed])
                continue;
            assigned[seed] = true;
            var sheet = new List<int> { seed };
            for (var cursor = 0; cursor < sheet.Count; cursor++)
            {
                var index = sheet[cursor];
                var (a, b, c) = triangles[index];
                if (!Continue(a, b) || !Continue(b, c) || !Continue(c, a))
                    return false;

                bool Continue(uint from, uint to)
                {
                    if (neighbors[Key(from, to)] is not [var first, var second])
                        return true;
                    var other = first.Index == index ? second : first;
                    var nextTurn = turn[index] ^ ((from < to) == other.Forward);
                    if (assigned[other.Index])
                        return turn[other.Index] == nextTurn;
                    assigned[other.Index] = true;
                    turn[other.Index] = nextTurn;
                    sheet.Add(other.Index);
                    return true;
                }
            }
            sheets.Add(sheet);
        }

        var corners = triangles.Select(t => (A: points[(int)t.A], B: points[(int)t.B], C: points[(int)t.C])).ToArray();
        var change = new List<int>();
        foreach (var sheet in sheets)
        {
            var largest = sheet.Select(index => (Index: index, Normal: Normal(corners[index])))
                .OrderByDescending(entry => entry.Normal.LengthSquared).Take(5);
            var (inside, outside) = (0, 0);
            foreach (var (index, normal) in largest)
            {
                var length = Math.Sqrt(normal.LengthSquared);
                if (length < 1e-9)
                    continue;
                var (a, b, c) = corners[index];
                var direction = (turn[index] ? -1d : 1d) * 1e-4;
                var center = a.OffsetFrom(default).Add(b.OffsetFrom(default)).Add(c.OffsetFrom(default)).Divide(3).AsPoint();
                var from = center.Along(normal.Divide(length), direction);
                foreach (var way in VoteDirections)
                {
                    if (Crossings(corners, from, way) is not { } count)
                        continue;
                    if ((count & 1) == 0)
                        outside++;
                    else
                        inside++;
                    break;
                }
            }
            var flip = inside > outside;
            change.AddRange(sheet.Where(index => turn[index] != flip));
        }
        foreach (var index in change)
        {
            var (a, b, c) = triangles[index];
            triangles[index] = (a, c, b);
        }
        return change.Count > 0;

        void Add(int i, uint from, uint to)
        {
            var key = Key(from, to);
            if (!neighbors.TryGetValue(key, out var at))
            {
                at = [];
                neighbors.Add(key, at);
            }
            at.Add(new(i, from < to));
        }
    }

    private static Vector3d Normal((Point3d A, Point3d B, Point3d C) face) =>
        face.B.OffsetFrom(face.A).Cross(face.C.OffsetFrom(face.A));

    private static int? Crossings((Point3d A, Point3d B, Point3d C)[] triangles, Point3d from, Vector3d way)
    {
        var count = 0;
        foreach (var (a, b, c) in triangles)
        {
            var e1 = b.OffsetFrom(a);
            var e2 = c.OffsetFrom(a);
            var p = way.Cross(e2);
            var determinant = e1.Dot(p);
            var size = Math.Sqrt(e1.LengthSquared) * Math.Sqrt(e2.LengthSquared);
            if (Math.Abs(determinant) <= 1e-9 * size)
                continue;
            var s = from.OffsetFrom(a);
            var u = s.Dot(p) / determinant;
            var q = s.Cross(e1);
            var v = way.Dot(q) / determinant;
            var along = e2.Dot(q) / determinant;
            if (along <= 0 || u < -1e-9 || v < -1e-9 || u + v > 1 + 1e-9)
                continue;
            if (u < 1e-9 || v < 1e-9 || u + v > 1 - 1e-9)
                return null;
            count++;
        }
        return count;
    }
}
