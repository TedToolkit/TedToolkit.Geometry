// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts partial coplanar overlap repair in SolidCore's faceted_exchange/mend.rs. See NOTICE.

namespace TedToolkit.Geometry;

internal static partial class FacetMeshRepair
{
    private readonly record struct FlatCorner(Point2d Local, Point3d World);
    private sealed record FlatCandidate(int Index, bool Up, FlatCorner[] Corners, Point2d Low, Point2d High);

    private static bool Flatten(List<Point3d> points, List<(uint A, uint B, uint C)> triangles, List<uint> parts)
    {
        var normals = new Vector3d?[triangles.Count];
        var buckets = new SortedDictionary<((int X, int Y, int Z) Normal, long Level), List<int>>();
        for (var i = 0; i < triangles.Count; i++)
        {
            if (FaceNormal(points, triangles[i]) is not { } direction)
                continue;
            var (x, y, z) = (Math.Abs(direction.X), Math.Abs(direction.Y), Math.Abs(direction.Z));
            var largest = z >= x && z >= y ? direction.Z : y >= x ? direction.Y : direction.X;
            var normal = largest < 0 ? direction.Scale(-1) : direction;
            normals[i] = normal;
            var level = normal.Dot(points[(int)triangles[i].A].OffsetFrom(default));
            var key = ((RoundBin(normal.X), RoundBin(normal.Y), RoundBin(normal.Z)),
                long.CreateSaturating(Math.Floor(level / OnEdge)));
            if (!buckets.TryGetValue(key, out var bucket))
            {
                bucket = [];
                buckets.Add(key, bucket);
            }
            bucket.Add(i);
        }
        var parents = Enumerable.Range(0, triangles.Count).ToArray();
        foreach (var ((normal, level), group) in buckets)
        {
            for (var i = 1; i < group.Count; i++)
                Unite(parents, group[0], group[i]);
            if (level < long.MaxValue && buckets.TryGetValue((normal, level + 1), out var above))
                Unite(parents, group[0], above[0]);
        }
        var cuts = new Dictionary<int, (bool Up, List<List<FlatCorner>> Pieces)>();
        var planes = buckets.Values.SelectMany(bucket => bucket).GroupBy(i => Root(parents, i)).OrderBy(group => group.Key);
        foreach (var group in planes)
        {
            var members = group.ToArray();
            if (members.Length < 2 || normals[members[0]] is not { } n)
                continue;
            var origin = points[(int)triangles[members[0]].A];
            var (x, y, z) = (Math.Abs(n.X), Math.Abs(n.Y), Math.Abs(n.Z));
            var seed = x <= y && x <= z ? new Vector3d(1, 0, 0) : y <= z ? new Vector3d(0, 1, 0) : new Vector3d(0, 0, 1);
            var u = n.Cross(seed);
            u = u.Divide(Math.Sqrt(u.LengthSquared));
            var v = n.Cross(u);
            var flats = new List<FlatCandidate>();
            foreach (var index in members)
            {
                var (a, b, c) = triangles[index];
                var polygon = new[] { Corner(a), Corner(b), Corner(c) };
                if (polygon.Any(corner => Math.Abs(corner.World.OffsetFrom(origin).Dot(n)) > OnEdge))
                    continue;
                var up = DoubledArea(polygon) > 0;
                if (!up)
                    (polygon[1], polygon[2]) = (polygon[2], polygon[1]);
                var low = new Point2d(polygon.Min(p => p.Local.X), polygon.Min(p => p.Local.Y));
                var high = new Point2d(polygon.Max(p => p.Local.X), polygon.Max(p => p.Local.Y));
                flats.Add(new(index, up, polygon, low, high));
            }
            if (!CollectCuts(flats, cuts))
                return false;

            FlatCorner Corner(uint index)
            {
                var point = points[(int)index];
                var delta = point.OffsetFrom(origin);
                return new(new(delta.Dot(u), delta.Dot(v)), point);
            }
        }
        if (cuts.Count == 0)
            return false;
        ApplyCuts(points, triangles, parts, cuts);
        return true;
    }

    private static bool CollectCuts(List<FlatCandidate> flats, Dictionary<int, (bool Up, List<List<FlatCorner>> Pieces)> cuts)
    {
        var ordered = flats.OrderBy(flat => flat.Low.X).ToArray();
        var overlap = Enumerable.Range(0, ordered.Length).Select(_ => new List<int>()).ToArray();
        for (var i = 0; i < ordered.Length; i++)
        for (var j = i + 1; j < ordered.Length && ordered[j].Low.X < ordered[i].High.X; j++)
        {
            var first = ordered[i];
            var second = ordered[j];
            if (!(second.Low.Y < first.High.Y && first.Low.Y < second.High.Y))
                continue;
            var a = first.Corners;
            var b = second.Corners;
            if (!FacetShells.TrianglesOverlap(a[0].Local, a[1].Local, a[2].Local, b[0].Local, b[1].Local, b[2].Local))
                continue;
            overlap[i].Add(j);
            overlap[j].Add(i);
        }
        for (var i = 0; i < ordered.Length; i++)
        {
            var flat = ordered[i];
            var takers = overlap[i].Select(j => ordered[j]).Where(other => other.Up != flat.Up || other.Index < flat.Index).ToArray();
            if (takers.Length == 0)
                continue;
            List<List<FlatCorner>> pieces = [flat.Corners.ToList()];
            foreach (var other in takers)
            {
                pieces = pieces.SelectMany(piece => SubtractTriangle(piece, other.Corners)).ToList();
                if (pieces.Count > 256)
                    return false;
            }
            cuts.Add(flat.Index, (flat.Up, pieces));
        }
        return true;
    }

    private static void ApplyCuts(List<Point3d> points, List<(uint A, uint B, uint C)> triangles, List<uint> parts,
        Dictionary<int, (bool Up, List<List<FlatCorner>> Pieces)> cuts)
    {
        var previous = triangles.ToArray();
        var owners = parts.ToArray();
        triangles.Clear();
        parts.Clear();
        var known = new Dictionary<(ulong, ulong, ulong), uint>();
        for (var i = 0; i < previous.Length; i++)
        {
            var source = previous[i];
            if (!cuts.TryGetValue(i, out var cut))
            {
                triangles.Add(source);
                parts.Add(owners[i]);
                continue;
            }
            foreach (var piece in cut.Pieces)
            {
                if (piece.Count == 0)
                    continue;
                var corners = piece.Select(corner => Use(corner.World, source)).ToArray();
                var a = corners[0];
                for (var j = 2; j < corners.Length; j++)
                {
                    var (b, c) = (corners[j - 1], corners[j]);
                    if (a == b || b == c || a == c || !Wide([piece[0], piece[j - 1], piece[j]]))
                        continue;
                    triangles.Add(cut.Up ? (a, b, c) : (a, c, b));
                    parts.Add(owners[i]);
                }
            }
        }

        uint Use(Point3d point, (uint A, uint B, uint C) source)
        {
            var bits = Bits(point);
            if (bits == Bits(points[(int)source.A]))
                return source.A;
            if (bits == Bits(points[(int)source.B]))
                return source.B;
            if (bits == Bits(points[(int)source.C]))
                return source.C;
            if (known.TryGetValue(bits, out var id))
                return id;
            id = (uint)points.Count;
            points.Add(point);
            known.Add(bits, id);
            return id;
        }
    }

    private static IEnumerable<List<FlatCorner>> SubtractTriangle(List<FlatCorner> piece, FlatCorner[] triangle)
    {
        var covered = piece;
        for (var i = 0; i < 3; i++)
        {
            covered = SplitPolygon(covered, triangle[i].Local, triangle[(i + 1) % 3].Local).Left;
            if (!Wide(covered))
                return [piece];
        }
        var result = new List<List<FlatCorner>>();
        var rest = piece;
        for (var i = 0; i < 3; i++)
        {
            var (left, right) = SplitPolygon(rest, triangle[i].Local, triangle[(i + 1) % 3].Local);
            if (Wide(right))
                result.Add(right);
            rest = left;
            if (!Wide(rest))
                break;
        }
        return result;
    }

    private static (List<FlatCorner> Left, List<FlatCorner> Right) SplitPolygon(List<FlatCorner> polygon, Point2d a, Point2d b)
    {
        const double on = 1e-7;
        var along = b.OffsetFrom(a);
        var length = Math.Max(double.Hypot(along.X, along.Y), 1e-300);
        var left = new List<FlatCorner>();
        var right = new List<FlatCorner>();
        for (var i = 0; i < polygon.Count; i++)
        {
            var current = polygon[i];
            var next = polygon[(i + 1) % polygon.Count];
            var first = along.Cross(current.Local.OffsetFrom(a)) / length;
            var second = along.Cross(next.Local.OffsetFrom(a)) / length;
            if (first >= -on)
                left.Add(current);
            if (first <= on)
                right.Add(current);
            if ((first > on && second < -on) || (first < -on && second > on))
            {
                var t = first / (first - second);
                var crossing = new FlatCorner(current.Local.Along(next.Local.OffsetFrom(current.Local), t),
                    current.World.Along(next.World.OffsetFrom(current.World), t));
                left.Add(crossing);
                right.Add(crossing);
            }
        }
        return (left, right);
    }

    private static bool Wide(IReadOnlyList<FlatCorner> piece)
    {
        if (piece.Count < 3)
            return false;
        var perimeter = 0d;
        for (var i = 0; i < piece.Count; i++)
        {
            var delta = piece[(i + 1) % piece.Count].Local.OffsetFrom(piece[i].Local);
            perimeter += double.Hypot(delta.X, delta.Y);
        }
        return DoubledArea(piece) > 1e-4 * perimeter;
    }

    private static double DoubledArea(IReadOnlyList<FlatCorner> corners)
    {
        var sum = 0d;
        for (var i = 0; i < corners.Count; i++)
        {
            var (a, b) = (corners[i].Local, corners[(i + 1) % corners.Count].Local);
            sum += a.X * b.Y - b.X * a.Y;
        }
        return sum;
    }

    private static (ulong, ulong, ulong) Bits(Point3d p) => (BitConverter.DoubleToUInt64Bits(p.X + 0d),
        BitConverter.DoubleToUInt64Bits(p.Y + 0d), BitConverter.DoubleToUInt64Bits(p.Z + 0d));

    private static int RoundBin(double value) => int.CreateSaturating(Math.Round(value * 1e4, MidpointRounding.AwayFromZero));
}
