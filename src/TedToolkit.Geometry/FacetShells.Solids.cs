// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's faceted_exchange/mend.rs solid grouping by face contact. See NOTICE.

namespace TedToolkit.Geometry;

internal static partial class FacetShells
{
    private const double OnEdgeTolerance = .02;
    private const double ContactTolerance = .001;
    private const long MostPairs = 4_000_000;

    private readonly record struct PlanarFace(Vector3d Normal, double Level, Point3d A, Point3d B, Point3d C);

    private readonly record struct Triangle2(Point2d A, Point2d B, Point2d C)
    {
        internal (Point2d From, Point2d To) Edge(int side) => side switch { 0 => (A, B), 1 => (B, C), _ => (C, A) };
    }

    internal static FacetShellData[] GetSolids(FacetShellData mesh)
    {
        var islands = GetIslands(mesh);
        if (islands.Length < 2)
            return [mesh];
        var measures = islands.Select(part => FacetSourceMesh.Measure(part.Points, part.Triangles, 1_000)).ToArray();
        if (measures.Any(measure => Math.Abs(measure.SignedVolume) < 1e-6))
            return [mesh];

        var extents = measures.Select(measure => measure.Bounds).ToArray();
        var faces = islands.Select(CreateFaces).ToArray();
        var parents = Enumerable.Range(0, islands.Length).ToArray();
        for (var i = 0; i < islands.Length; i++)
        for (var j = i + 1; j < islands.Length; j++)
        {
            if (extents[i] is not { } first || extents[j] is not { } second || !Near(first, second) ||
                FindRoot(parents, i) == FindRoot(parents, j) || !LieAgainst(faces[i], faces[j]))
                continue;
            JoinRoots(parents, i, j);
        }
        var groups = new SortedDictionary<int, List<FacetShellData>>();
        for (var i = 0; i < islands.Length; i++)
        {
            var root = FindRoot(parents, i);
            if (!groups.TryGetValue(root, out var group))
            {
                group = [];
                groups.Add(root, group);
            }
            group.Add(islands[i]);
        }
        return [.. groups.Values.Select(Append)];
    }

    private static FacetShellData Append(List<FacetShellData> group)
    {
        var points = new List<Point3d>();
        var faces = new List<(uint A, uint B, uint C)>();
        foreach (var piece in group)
        {
            var start = (uint)points.Count;
            points.AddRange(piece.Points);
            foreach (var (a, b, c) in piece.Triangles)
                faces.Add((start + a, start + b, start + c));
        }
        return new(points.ToArray(), faces.ToArray());
    }

    private static List<PlanarFace> CreateFaces(FacetShellData mesh)
    {
        var result = new List<PlanarFace>();
        foreach (var (i, j, k) in mesh.Triangles)
        {
            var (a, b, c) = (mesh.Points[i], mesh.Points[j], mesh.Points[k]);
            var normal = b.OffsetFrom(a).Cross(c.OffsetFrom(a));
            var length = Math.Sqrt(normal.LengthSquared);
            if (!(length > 1e-9))
                continue;
            normal = normal.Divide(length);
            result.Add(new(normal, normal.Dot(a.OffsetFrom(default)), a, b, c));
        }
        return result;
    }

    private static bool Near((Point3d Min, Point3d Max) first, (Point3d Min, Point3d Max) second) =>
        first.Min.X <= second.Max.X + OnEdgeTolerance && second.Min.X <= first.Max.X + OnEdgeTolerance &&
        first.Min.Y <= second.Max.Y + OnEdgeTolerance && second.Min.Y <= first.Max.Y + OnEdgeTolerance &&
        first.Min.Z <= second.Max.Z + OnEdgeTolerance && second.Min.Z <= first.Max.Z + OnEdgeTolerance;

    private static bool LieAgainst(List<PlanarFace> first, List<PlanarFace> second)
    {
        if ((long)first.Count * second.Count > MostPairs)
            return true;
        foreach (var a in first)
        {
            var (x, y, z) = (Math.Abs(a.Normal.X), Math.Abs(a.Normal.Y), Math.Abs(a.Normal.Z));
            var drop = z >= x && z >= y ? 2 : y >= x ? 1 : 0;
            var mine = new Triangle2(Project(a.A, drop), Project(a.B, drop), Project(a.C, drop));
            foreach (var b in second)
            {
                if (!(a.Normal.Dot(b.Normal) < -1 + 1e-9 && Math.Abs(a.Level + b.Level) < OnEdgeTolerance))
                    continue;
                var other = new Triangle2(Project(b.A, drop), Project(b.B, drop), Project(b.C, drop));
                if (!Separates(mine, other) && !Separates(other, mine))
                    return true;
            }
        }
        return false;

        static Point2d Project(Point3d p, int drop) => drop switch { 0 => new(p.Y, p.Z), 1 => new(p.Z, p.X), _ => new(p.X, p.Y) };
    }

    private static bool Separates(Triangle2 first, Triangle2 second)
    {
        for (var i = 0; i < 3; i++)
        {
            var (from, to) = first.Edge(i);
            var axis = new Vector2d(to.Y - from.Y, from.X - to.X);
            var length = double.Hypot(axis.X, axis.Y);
            if (length < 1e-12)
                continue;
            var a = Span(first, axis, length);
            var b = Span(second, axis, length);
            if (double.MinNumber(a.High, b.High) - double.MaxNumber(a.Low, b.Low) <= ContactTolerance)
                return true;
        }
        return false;

        static (double Low, double High) Span(Triangle2 triangle, Vector2d vector, double length)
        {
            var a = triangle.A.OffsetFrom(default).Dot(vector) / length;
            var b = triangle.B.OffsetFrom(default).Dot(vector) / length;
            var c = triangle.C.OffsetFrom(default).Dot(vector) / length;
            return (double.MinNumber(a, double.MinNumber(b, c)), double.MaxNumber(a, double.MaxNumber(b, c)));
        }
    }

    internal static bool TrianglesOverlap(Point2d a, Point2d b, Point2d c, Point2d d, Point2d e, Point2d f)
    {
        var first = new Triangle2(a, b, c);
        var second = new Triangle2(d, e, f);
        return !Separates(first, second) && !Separates(second, first);
    }

    private static void JoinRoots(int[] parent, int first, int second)
    {
        var a = FindRoot(parent, first);
        var b = FindRoot(parent, second);
        parent[Math.Max(a, b)] = Math.Min(a, b);
    }

    private static int FindRoot(int[] parent, int at)
    {
        while (parent[at] != at)
        {
            parent[at] = parent[parent[at]];
            at = parent[at];
        }
        return at;
    }
}
