// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the oriented polygon boundary construction in SolidCore's faceted_exchange/faces.rs. See NOTICE.

namespace TedToolkit.Geometry;

internal static partial class FacetFaceRecovery
{
    private static FacetPolygon? Merge(List<int> members, Point3d[] points, List<Facet> facets,
        Dictionary<(int From, int To), int> owners, Vector3d normal, double precision)
    {
        var selected = members.ToHashSet();
        var open = new Dictionary<(int From, int To), int>();
        var source = new Dictionary<int, uint>();
        foreach (var id in members)
        {
            var facet = facets[id];
            for (var side = 0; side < 3; side++)
            {
                var edge = facet.Edge(side);
                var originalId = facet.Source.At(side);
                source[edge.From] = source.TryGetValue(edge.From, out var known) ? Math.Min(known, originalId) : originalId;
                if (selected.Contains(Across(edge, owners)))
                    continue;
                var reverse = (edge.To, edge.From);
                if (open.TryGetValue(reverse, out var count) && count > 0)
                    open[reverse] = count - 1;
                else
                    open[edge] = open.GetValueOrDefault(edge) + 1;
            }
        }
        var next = new SortedDictionary<int, int>();
        foreach (var ((from, to), count) in open)
        {
            if (count > 1 || (count == 1 && !next.TryAdd(from, to)))
                return null;
        }

        uint[]? outer = null;
        var holes = new List<uint[]>();
        while (next.Count > 0)
        {
            var (start, at) = next.First();
            next.Remove(start);
            var ring = new List<int> { start };
            while (at != start)
            {
                ring.Add(at);
                if (!next.Remove(at, out at))
                    return null;
            }
            if (ring.Count < 3)
                return null;

            var turn = AreaVector(points, ring).Dot(normal);
            var own = ring.Select(id => source[id]).ToArray();
            if (turn > 0 && outer is null)
                outer = own;
            else if (turn < 0)
                holes.Add(own);
            else
                return null;
        }

        if (outer is null || !FacetBoundary.AreRingsResolvable(points, [outer, .. holes], precision))
            return null;
        return new(outer, holes.ToArray());
    }

    private static Vector3d AreaVector(Point3d[] points, List<int> ring)
    {
        var origin = points[ring[0]];
        var area = default(Vector3d);
        for (var i = 1; i < ring.Count - 1; i++)
            area = area.Add(points[ring[i]].OffsetFrom(origin).Cross(points[ring[i + 1]].OffsetFrom(origin)));
        return area;
    }
}
