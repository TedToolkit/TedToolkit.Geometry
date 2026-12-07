// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the certified planar section hints in SolidCore's mesh_reconstruction/curves.rs. See NOTICE.

namespace TedToolkit.Geometry;

internal static partial class FacetReconstruction
{
    private readonly record struct SectionCircle(Vector2d Center, double Radius);

    private static SectionCircle[] FindCircleHints(FacetShellData mesh, Vector3d axis, double tolerance,
        CancellationToken cancellationToken)
    {
        var epsilon = Math.Min(tolerance, 1e-3) * .01;
        if (!TrySectionFrame(default, axis, out var frame))
            return [];
        var (heights, projected) = ProjectSection(mesh, axis, frame);
        var levels = new List<double>();
        foreach (var (a, b, c) in mesh.Triangles)
        {
            var (u, v, w) = (heights[a], heights[b], heights[c]);
            if (Math.Max(u, Math.Max(v, w)) - Math.Min(u, Math.Min(v, w)) <= 3 * epsilon)
                levels.Add((u + v + w) / 3);
        }
        levels.Sort();
        var circles = new List<SectionCircle>();
        var last = double.NegativeInfinity;
        var sampled = 0;
        foreach (var level in levels)
        {
            if (level - last <= 3 * epsilon)
                continue;
            last = level;
            if (++sampled > 64)
                return [];
            cancellationToken.ThrowIfCancellationRequested();
            if (ReadHintSection(mesh, heights, projected, level, epsilon) is not { } rings)
                continue;
            foreach (var ring in rings)
            foreach (var arc in FitSectionRing(ring, tolerance, epsilon).Segments.OfType<ProfileArc>())
            {
                var center = new Vector2d(arc.Center.X, arc.Center.Y);
                if (circles.Any(circle => (circle.Center - center).Length <= 10 * epsilon &&
                    Math.Abs(circle.Radius - arc.Radius) <= 10 * epsilon))
                    continue;
                circles.Add(new(center, arc.Radius));
                if (circles.Count > 128)
                    return [];
            }
        }
        return [.. circles];
    }

    private static bool TrySectionFrame(Point3d origin, Vector3d axis, out Frame3d frame)
    {
        var horizontal = Math.Abs(axis.Z) > .9 ? new Vector3d(1, 0, 0) : new(-axis.Y, axis.X, 0);
        horizontal = horizontal.Subtract(axis.Scale(horizontal.Dot(axis)));
        return Frame3d.TryCreate(origin, horizontal, axis.Cross(horizontal), out frame);
    }

    private static (double[] Heights, Vector2d[] Positions) ProjectSection(FacetShellData mesh, Vector3d axis, Frame3d frame)
    {
        var heights = new double[mesh.Points.Length];
        var planar = new Vector2d[heights.Length];
        for (var i = 0; i < heights.Length; i++)
        {
            var position = mesh.Points[i];
            heights[i] = position.OffsetFrom(default).Dot(axis);
            var local = position.OffsetFrom(frame.Origin);
            planar[i] = new(local.Dot(frame.XAxis), local.Dot(frame.YAxis));
        }
        return (heights, planar);
    }

    private static Vector2d[][]? ReadHintSection(FacetShellData mesh, double[] heights, Vector2d[] projected, double level, double epsilon)
    {
        var cap = new SortedDictionary<(uint, uint), int>();
        foreach (var (a, b, c) in mesh.Triangles)
        {
            if (Math.Abs(heights[a] - level) > 3 * epsilon || Math.Abs(heights[b] - level) > 3 * epsilon ||
                Math.Abs(heights[c] - level) > 3 * epsilon)
                continue;
            Add(a, b);
            Add(b, c);
            Add(c, a);
        }
        var graph = new SortedDictionary<uint, List<uint>>();
        foreach (var ((a, b), count) in cap)
        {
            if (count == 2)
                continue;
            if (count != 1)
                return null;
            Connect(a, b);
            Connect(b, a);
        }
        if (graph.Count == 0 || graph.Count > MaximumSectionVertices || graph.Values.Any(list => list.Count != 2))
            return null;
        var rings = new List<Vector2d[]>();
        while (graph.Count > 0)
        {
            if (rings.Count >= 50)
                return null;
            var first = graph.First().Key;
            var point = first;
            uint? last = null;
            var ring = new List<Vector2d>();
            do
            {
                if (!graph.Remove(point, out var neighbors) || neighbors[0] == neighbors[1])
                    return null;
                var next = neighbors[0] == last ? neighbors[1] : neighbors[0];
                ring.Add(projected[point]);
                last = point;
                point = next;
            } while (point != first);
            if (ring.Count < 3)
                return null;
            rings.Add([.. ring]);
        }
        return [.. rings];

        void Add(uint a, uint b)
        {
            var key = Undirected(a, b);
            cap[key] = cap.GetValueOrDefault(key) + 1;
        }

        void Connect(uint from, uint to)
        {
            if (!graph.TryGetValue(from, out var list))
            {
                list = [];
                graph.Add(from, list);
            }
            list.Add(to);
        }
    }
}
