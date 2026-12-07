// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's faceted_exchange/faces.rs. See NOTICE.

namespace TedToolkit.Geometry;

internal sealed record FacetPolygon(uint[] Outer, uint[][] Holes);

internal sealed record FacetFaces(Point3d[] Points, FacetPolygon[] Polygons);

internal enum FacetFaceRefusal
{
    None,
    Precision,
    Coordinate,
}

internal static partial class FacetFaceRecovery
{
    private readonly record struct Corners<T>(T A, T B, T C)
    {
        internal T At(int corner) => corner switch { 0 => A, 1 => B, _ => C };
    }

    private readonly record struct Facet(Corners<uint> Source, Corners<int> Joined, Corners<Point3d> Points,
        Vector3d Normal, double Area, Vector3d? Facing, bool Thin)
    {
        internal (int From, int To) Edge(int side) => (Joined.At(side), Joined.At((side + 1) % 3));
        internal FacetPolygon AsPolygon() => new([Source.A, Source.B, Source.C], []);
    }

    private struct PlaneFit(Point3d origin)
    {
        private Vector3d _normals;
        private Vector3d _weightedCentroids;
        private double _weight;

        internal void Include(Facet face)
        {
            var (a, b, c) = face.Points;
            var sum = a.OffsetFrom(origin).Add(b.OffsetFrom(origin)).Add(c.OffsetFrom(origin));
            _normals = _normals.Add(face.Normal);
            _weightedCentroids = _weightedCentroids.Add(sum.Scale(face.Area).Divide(3));
            _weight += face.Area;
        }

        internal double Offset(Point3d point) =>
            point.OffsetFrom(origin).Subtract(_weightedCentroids.Divide(_weight)).Dot(_normals) / Norm(_normals);
    }

    internal static FacetFaceRefusal Recover(ReadOnlySpan<Point3d> positions,
        ReadOnlySpan<(uint A, uint B, uint C)> triangles, double precision, out FacetFaces? faces)
    {
        faces = null;
        var flat = precision / 10;
        if (!(flat > 0 && double.IsFinite(precision)))
            return FacetFaceRefusal.Precision;

        var names = new Dictionary<Point3d, uint>();
        var originalPoints = new List<Point3d>();
        var named = new List<Corners<uint>>();
        foreach (var (ia, ib, ic) in triangles)
        {
            if (ia >= positions.Length || ib >= positions.Length || ic >= positions.Length)
                continue;
            var a = positions[(int)ia];
            var b = positions[(int)ib];
            var c = positions[(int)ic];
            if (!a.IsFinite || !b.IsFinite || !c.IsFinite)
                return FacetFaceRefusal.Coordinate;
            named.Add(new(Name(a), Name(b), Name(c)));
        }

        var points = originalPoints.ToArray();
        var one = FacetBoundary.GetCoincidentVertices(points, flat);
        var facets = new List<Facet>(named.Count);
        var owners = new Dictionary<(int From, int To), int>();
        foreach (var source in named)
        {
            var (a, b, c) = (one[source.A], one[source.B], one[source.C]);
            if (a == b || b == c || c == a)
                continue;
            var ab = points[b].OffsetFrom(points[a]);
            var bc = points[c].OffsetFrom(points[b]);
            var ac = points[c].OffsetFrom(points[a]);
            var normal = ab.Cross(ac);
            var area = Norm(normal);
            var longest = Math.Max(ab.LengthSquared, Math.Max(bc.LengthSquared, ac.LengthSquared));
            var facet = new Facet(source, new(a, b, c), new(points[a], points[b], points[c]), normal, area,
                double.IsFinite(area) && area > 1e-12 * longest ? normal.Divide(area) : null,
                area < precision * Math.Sqrt(longest));
            for (var side = 0; side < 3; side++)
            {
                var edge = facet.Edge(side);
                if (!owners.TryAdd(edge, facets.Count))
                    owners[edge] = -1;
            }
            facets.Add(facet);
        }

        var regions = FollowRegions(facets, owners, flat);
        var polygons = new List<FacetPolygon>();
        foreach (var (members, facing) in regions.Values)
        {
            if (members.Count == 1 || facing is not { } normal)
            {
                polygons.AddRange(members.Select(i => facets[i].AsPolygon()));
                continue;
            }
            if (Merge(members, points, facets, owners, normal, precision) is { } merged)
            {
                polygons.Add(merged);
                continue;
            }

            // Detach thin boundary facets if their presence prevents a distinguishable outer ring or hole.
            var ids = members.ToHashSet();
            var rim = new List<int>();
            var rest = new List<int>();
            foreach (var i in members)
            {
                var facet = facets[i];
                (facet.Thin && HasBoundaryEdge(facet, ids, owners) ? rim : rest).Add(i);
            }
            if (rim.Count > 0 && rest.Count > 1 && Merge(rest, points, facets, owners, normal, precision) is { } inner)
            {
                polygons.Add(inner);
                polygons.AddRange(rim.Select(i => facets[i].AsPolygon()));
            }
            else
                polygons.AddRange(members.Select(i => facets[i].AsPolygon()));
        }

        faces = Compact(points, polygons);
        return FacetFaceRefusal.None;

        uint Name(Point3d point)
        {
            if (names.TryGetValue(point, out var id))
                return id;
            id = (uint)originalPoints.Count;
            originalPoints.Add(point);
            names.Add(point, id);
            return id;
        }
    }

    private static SortedDictionary<int, (List<int> Facets, Vector3d? Normal)> FollowRegions(List<Facet> facets,
        Dictionary<(int From, int To), int> owners, double tolerance)
    {
        var visited = new bool[facets.Count];
        var regions = new SortedDictionary<int, (List<int>, Vector3d?)>();
        var work = new Queue<int>();
        foreach (var seed in Enumerable.Range(0, facets.Count).OrderByDescending(i => facets[i].Area, AreaComparer))
        {
            if (visited[seed])
                continue;
            visited[seed] = true;
            var first = seed;
            var members = new List<int> { seed };
            var start = facets[seed];
            if (start.Facing is { } normal)
            {
                var plane = new PlaneFit(start.Points.A);
                plane.Include(start);
                work.Enqueue(seed);
                while (work.TryDequeue(out var index))
                {
                    var facet = facets[index];
                    for (var side = 0; side < 3; side++)
                    {
                        var next = Across(facet.Edge(side), owners);
                        if (next < 0 || visited[next])
                            continue;
                        var neighbor = facets[next];
                        var (a, b, c) = neighbor.Points;
                        if (!(Math.Abs(plane.Offset(a)) <= tolerance && Math.Abs(plane.Offset(b)) <= tolerance &&
                            Math.Abs(plane.Offset(c)) <= tolerance &&
                            (neighbor.Facing is not { } facing || facing.Dot(normal) > 0)))
                            continue;
                        visited[next] = true;
                        first = Math.Min(first, next);
                        members.Add(next);
                        work.Enqueue(next);
                        plane.Include(neighbor);
                    }
                }
            }
            regions.Add(first, (members, start.Facing));
        }
        return regions;
    }

    private static int Across((int From, int To) edge, Dictionary<(int From, int To), int> owners) =>
        owners.TryGetValue(edge, out var current) && current >= 0 &&
        owners.TryGetValue((edge.To, edge.From), out var reverse) ? reverse : -1;

    private static bool HasBoundaryEdge(Facet facet, HashSet<int> group, Dictionary<(int From, int To), int> owners)
    {
        for (var side = 0; side < 3; side++)
        {
            if (!group.Contains(Across(facet.Edge(side), owners)))
                return true;
        }
        return false;
    }

    private static FacetFaces Compact(Point3d[] points, List<FacetPolygon> polygons)
    {
        var kept = new List<Point3d>();
        var renumbered = new Dictionary<uint, uint>();
        foreach (var polygon in polygons)
        {
            Renumber(polygon.Outer);
            foreach (var hole in polygon.Holes)
                Renumber(hole);
        }
        return new(kept.ToArray(), polygons.ToArray());

        void Renumber(uint[] ring)
        {
            for (var i = 0; i < ring.Length; i++)
            {
                var old = ring[i];
                if (!renumbered.TryGetValue(old, out var compact))
                {
                    compact = (uint)kept.Count;
                    kept.Add(points[old]);
                    renumbered.Add(old, compact);
                }
                ring[i] = compact;
            }
        }
    }

    private static double Norm(Vector3d vector) => Math.Sqrt(vector.LengthSquared);

    // Matches the source sort order even when the computed area is nonfinite.
    private static readonly IComparer<double> AreaComparer = Comparer<double>.Create((a, b) =>
        TotalOrderKey(a).CompareTo(TotalOrderKey(b)));

    private static long TotalOrderKey(double value)
    {
        var bits = BitConverter.DoubleToInt64Bits(value);
        return bits < 0 ? bits ^ long.MaxValue : bits;
    }
}
