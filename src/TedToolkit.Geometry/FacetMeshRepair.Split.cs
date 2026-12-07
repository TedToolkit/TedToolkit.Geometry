// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the open-edge split search in SolidCore's faceted_exchange/mend.rs. See NOTICE.

namespace TedToolkit.Geometry;

internal static partial class FacetMeshRepair
{
    private const int MostCells = 512;

    private static bool SplitAtCorners(Point3d[] points, List<(uint A, uint B, uint C)> triangles, List<uint> parts)
    {
        var uses = CountUses(triangles);
        var corners = OpenCorners(uses);
        if (corners.Length == 0)
            return false;
        var low = points[corners[0]];
        var high = low;
        foreach (var id in corners)
        {
            var point = points[id];
            low = new(Math.Min(low.X, point.X), Math.Min(low.Y, point.Y), Math.Min(low.Z, point.Z));
            high = new(Math.Max(high.X, point.X), Math.Max(high.Y, point.Y), Math.Max(high.Z, point.Z));
        }

        var width = Math.Max(high.OffsetFrom(low).MaximumMagnitude / 48, 1);
        var grid = new Dictionary<Cell, List<uint>>();
        foreach (var id in corners)
            Save(grid, GetCell(points[id]), id);
        var found = new List<(double Along, uint Corner)>();
        var originalCount = triangles.Count;
        var split = false;
        for (var i = 0; i < originalCount; i++)
        {
            var (first, second, third) = triangles[i];
            for (var side = 0; side < 3; side++)
            {
                var (a, b, across) = side switch { 0 => (first, second, third), 1 => (second, third, first), _ => (third, first, second) };
                if (uses.GetValueOrDefault(Key(a, b)) != 1)
                    continue;
                var start = points[a];
                var end = points[b];
                var direction = end.OffsetFrom(start);
                var lengthSquared = direction.LengthSquared;
                if (lengthSquared < Same * Same)
                    continue;
                var margin = OnEdge / Math.Sqrt(lengthSquared);
                found.Clear();
                foreach (var id in Search(start, end))
                {
                    if (id == a || id == b || id == across)
                        continue;
                    var delta = points[id].OffsetFrom(start);
                    var along = delta.Dot(direction) / lengthSquared;
                    if (along <= margin || along >= 1 - margin)
                        continue;
                    if (delta.Subtract(direction.Scale(along)).LengthSquared < OnEdge * OnEdge)
                        found.Add((along, id));
                }
                if (found.Count == 0)
                    continue;

                var current = a;
                var firstPiece = true;
                foreach (var (_, id) in found.OrderBy(v => v.Along).Append((Along: 1d, Corner: b)))
                {
                    if (current == id)
                        continue;
                    var piece = (current, id, across);
                    if (firstPiece)
                    {
                        triangles[i] = piece;
                        firstPiece = false;
                    }
                    else
                    {
                        triangles.Add(piece);
                        parts.Add(parts[i]);
                    }
                    current = id;
                }
                split = true;
                break;
            }
        }
        return split;

        Cell GetCell(Point3d point) => Cell.At(point.OffsetFrom(low).AsPoint(), width);

        IEnumerable<uint> Search(Point3d a, Point3d b)
        {
            var from = GetCell(new(a.X - OnEdge, a.Y - OnEdge, a.Z - OnEdge));
            var to = GetCell(new(b.X - OnEdge, b.Y - OnEdge, b.Z - OnEdge));
            var first = new Cell(Math.Min(from.X, to.X), Math.Min(from.Y, to.Y), Math.Min(from.Z, to.Z)).Shift(-1, -1, -1);
            var last = new Cell(Math.Max(from.X, to.X), Math.Max(from.Y, to.Y), Math.Max(from.Z, to.Z)).Shift(1, 1, 1);
            var cells = ((double)last.X - first.X + 1) * ((double)last.Y - first.Y + 1) * ((double)last.Z - first.Z + 1);
            if (cells > MostCells)
            {
                foreach (var corner in corners)
                    yield return corner;
                yield break;
            }
            foreach (var x in Range(first.X, last.X))
            foreach (var y in Range(first.Y, last.Y))
            foreach (var z in Range(first.Z, last.Z))
            {
                if (grid.TryGetValue(new(x, y, z), out var entries))
                {
                    foreach (var corner in entries)
                        yield return corner;
                }
            }
        }

        static IEnumerable<long> Range(long start, long end)
        {
            for (var value = start; ; value++)
            {
                yield return value;
                if (value == end)
                    yield break;
            }
        }
    }
}
