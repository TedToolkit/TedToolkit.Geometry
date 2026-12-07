// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts constrained cut-cap assembly in SolidCore's mesh_reconstruction/cap.rs. See NOTICE.

namespace TedToolkit.Geometry;

internal static partial class FacetReconstruction
{
    private sealed record CapRing(uint[] Indices, Vector2d[] Positions, PlanarProfileLoop Polygon, double Area);

    private static bool CapShoulder(List<Point3d> points, List<(uint A, uint B, uint C)> output, SortedDictionary<uint, uint> rim,
        Vector3d axis, bool positive, double epsilon, CancellationToken cancellationToken)
    {
        var origin = points[(int)rim.First().Key];
        var horizontal = Math.Abs(axis.Z) > .9 ? new Vector3d(1, 0, 0) : new(-axis.Y, axis.X, 0);
        if (!Frame3d.TryCreate(origin, horizontal, axis.Cross(horizontal), out var frame))
            return false;
        var rings = new List<CapRing>();
        while (rim.Count > 0)
        {
            var start = rim.First().Key;
            var current = start;
            var indices = new List<uint>();
            var positions = new List<Vector2d>();
            do
            {
                var offset = points[(int)current].OffsetFrom(origin);
                positions.Add(new(offset.Dot(frame.XAxis), offset.Dot(frame.YAxis)));
                indices.Add(current);
                if (!rim.Remove(current, out current))
                    return false;
            } while (current != start);
            if (positions.Count < 3)
                return false;
            var uv = positions.ToArray();
            var polygon = SectionPolygon(uv);
            var area = Math.Abs(polygon.GetSignedArea().Value);
            if (!(area > epsilon * epsilon))
                return false;
            rings.Add(new([.. indices], uv, polygon, area));
        }
        if (!CheckCapConstraints(rings, cancellationToken))
            return false;
        var parent = new int[rings.Count];
        var depth = new int[rings.Count];
        for (var i = 0; i < rings.Count; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            parent[i] = -1;
            var probe = rings[i].Polygon.Segments[0].Start;
            for (var j = 0; j < rings.Count; j++)
            {
                if (i == j)
                    continue;
                if (rings[j].Polygon.Contains(probe) is not { } inside)
                    return false;
                if (!inside)
                    continue;
                depth[i]++;
                if (parent[i] < 0 || rings[j].Area < rings[parent[i]].Area)
                    parent[i] = j;
            }
        }
        for (var i = 0; i < rings.Count; i++)
        {
            if ((depth[i] & 1) != 0)
                continue;
            var holes = Enumerable.Range(0, rings.Count).Where(j => parent[j] == i).Select(j => rings[j]).ToArray();
            if (!TriangulateCapRegion(rings[i], holes, output, positive, epsilon))
                return false;
        }
        return output.Count <= 50_000;
    }

    private static bool CheckCapConstraints(List<CapRing> rings, CancellationToken cancellationToken)
    {
        var edges = new List<(Vector2d A, Vector2d B, uint Start, uint End)>();
        foreach (var ring in rings)
        for (var i = 0; i < ring.Indices.Length; i++)
        {
            var j = (i + 1) % ring.Indices.Length;
            edges.Add((ring.Positions[i], ring.Positions[j], ring.Indices[i], ring.Indices[j]));
        }
        var ordered = edges.OrderBy(edge => Math.Min(edge.A.X, edge.B.X)).ToArray();
        for (var i = 0; i < ordered.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var (a, b, start, end) = ordered[i];
            var upper = Math.Max(a.X, b.X);
            for (var j = i + 1; j < ordered.Length; j++)
            {
                var (c, d, first, last) = ordered[j];
                if (Math.Min(c.X, d.X) > upper)
                    break;
                if (start == first || start == last || end == first || end == last)
                    continue;
                if (Math.Min(a.Y, b.Y) <= Math.Max(c.Y, d.Y) && Math.Min(c.Y, d.Y) <= Math.Max(a.Y, b.Y) &&
                    Separates(a, b, c, d) && Separates(c, d, a, b))
                    return false;
            }
        }
        return true;

        static bool Separates(Vector2d a, Vector2d b, Vector2d c, Vector2d d)
        {
            var first = (b - a).Cross(c - a);
            var last = (b - a).Cross(d - a);
            return first == 0 || last == 0 || (first < 0) != (last < 0);
        }
    }

    private static bool TriangulateCapRegion(CapRing outer, CapRing[] holes, List<(uint A, uint B, uint C)> output,
        bool positive, double epsilon)
    {
        var vertices = new List<uint>();
        var runs = new List<uint[]>();
        var boundary = Simplify(outer);
        var cutouts = holes.Select(Simplify).ToArray();
        var (positions, indices) = FacetPolygonTriangulation.Triangulate(boundary, cutouts);
        if (indices.Length == 0)
            return false;
        var area = 0d;
        var triangles = new List<(uint A, uint B, uint C)>();
        foreach (var (a, b, c) in indices)
        {
            var p = positions[a];
            var turn = positions[b].OffsetFrom(p).Cross(positions[c].OffsetFrom(p));
            if (!(turn > 0))
                return false;
            area += turn * .5;
            var (u, v, w) = (vertices[(int)a], vertices[(int)b], vertices[(int)c]);
            triangles.Add(positive ? (u, w, v) : (u, v, w));
        }
        var expected = outer.Area - holes.Sum(hole => hole.Area);
        var span = Math.Sqrt(outer.Area);
        if (Math.Abs(area - expected) > epsilon * Math.Max(span, 1) * 10)
            return false;
        foreach (var run in runs)
            if (!RestoreCapSubdivision(triangles, run))
                return false;
        output.AddRange(triangles);
        return true;

        Point2d[] Simplify(CapRing ring)
        {
            var positions = ring.Positions;
            var corners = Enumerable.Range(0, positions.Length).ToList();
            var linearTolerance = epsilon / corners.Count;
            while (corners.Count > 3)
            {
                var removed = false;
                for (var i = 0; i < corners.Count; i++)
                {
                    var a = positions[corners[(i + corners.Count - 1) % corners.Count]];
                    var b = positions[corners[(i + 1) % corners.Count]];
                    if (SegmentDistance(a, b, positions[corners[i]]) > linearTolerance)
                        continue;
                    corners.RemoveAt(i);
                    removed = true;
                    break;
                }
                if (!removed)
                    break;
            }
            var result = new Point2d[corners.Count];
            for (var i = 0; i < corners.Count; i++)
            {
                var a = corners[i];
                var b = corners[(i + 1) % corners.Count];
                var length = (b + positions.Length - a) % positions.Length;
                if (length > 1)
                    runs.Add([.. Enumerable.Range(0, length + 1).Select(step => ring.Indices[(a + step) % positions.Length])]);
                result[i] = new(positions[a].X, positions[a].Y);
                vertices.Add(ring.Indices[a]);
            }
            return result;
        }
    }

    private static bool RestoreCapSubdivision(List<(uint A, uint B, uint C)> triangles, uint[] run)
    {
        var key = Undirected(run[0], run[^1]);
        for (var i = 0; i < triangles.Count; i++)
        {
            var (a, b, c) = triangles[i];
            var (first, last, tip) = Undirected(a, b) == key ? (a, b, c) :
                Undirected(b, c) == key ? (b, c, a) : (c, a, b);
            if (Undirected(first, last) != key)
                continue;
            if (first != run[0])
                Array.Reverse(run);
            triangles[i] = (run[0], run[1], tip);
            for (var j = 1; j + 1 < run.Length; j++)
                triangles.Add((run[j], run[j + 1], tip));
            return true;
        }
        return false;
    }
}
