// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the matching cap and wall certificates in SolidCore's mesh_reconstruction/mod.rs. See NOTICE.

using ProjectedCell = (long X, long Y);

namespace TedToolkit.Geometry;

internal sealed record FacetExtrusionSection(Frame3d Frame, double Height, Vector2d[][] Rings);

internal static partial class FacetReconstruction
{
    private const int MaximumSectionVertices = 8_192;
    private const int MaximumWallChecks = 32_000_000;

    internal static FacetExtrusionSection? MatchSection(FacetShellData mesh, Vector3d axis, double epsilon,
        CancellationToken cancellationToken, bool requireStraightWalls = true)
    {
        var lower = double.PositiveInfinity;
        var upper = double.NegativeInfinity;
        var heights = new double[mesh.Points.Length];
        for (var i = 0; i < heights.Length; i++)
        {
            heights[i] = axis.Dot(mesh.Points[i].OffsetFrom(default));
            lower = Math.Min(lower, heights[i]);
            upper = Math.Max(upper, heights[i]);
        }
        if (!(upper - lower > epsilon))
            return null;
        var origin = axis.Scale(lower).AsPoint();
        var horizontal = Math.Abs(axis.Z) > .9 ? new Vector3d(1, 0, 0) : new(-axis.Y, axis.X, 0);
        horizontal = horizontal.Subtract(axis.Scale(horizontal.Dot(axis)));
        if (!Frame3d.TryCreate(origin, horizontal, axis.Cross(horizontal), out var frame))
            return null;
        var planar = mesh.Points.Select(point =>
        {
            var delta = point.OffsetFrom(origin);
            return new Vector2d(delta.Dot(frame.XAxis), delta.Dot(frame.YAxis));
        }).ToArray();

        var lowerEdges = new Dictionary<(uint, uint), int>();
        var upperEdges = new Dictionary<(uint, uint), int>();
        foreach (var (a, b, c) in mesh.Triangles)
        {
            if (OnLevel(a, lower) && OnLevel(b, lower) && OnLevel(c, lower))
                CountEdges(lowerEdges, a, b, c);
            else if (OnLevel(a, upper) && OnLevel(b, upper) && OnLevel(c, upper))
                CountEdges(upperEdges, a, b, c);
            else if (requireStraightWalls)
            {
                var (p, q, r) = (planar[a], planar[b], planar[c]);
                var length = Math.Max((q - p).Length, Math.Max((r - q).Length, (p - r).Length));
                if (Math.Abs((q - p).Cross(r - p)) > 3 * epsilon * length)
                    return null;
            }
        }
        if (lowerEdges.Count == 0 || upperEdges.Count == 0)
            return null;
        var positions = ProjectCells(planar, epsilon, out var keys);
        var first = BuildSectionBoundary(lowerEdges, keys, positions, epsilon);
        var last = BuildSectionBoundary(upperEdges, keys, positions, epsilon);
        if (first is null || last is null || first.Count == 0 || first.Count != last.Count ||
            first.Any(pair => !last.TryGetValue(pair.Key, out var neighbors) || pair.Value != neighbors))
            return null;
        if (!requireStraightWalls)
            return ReadSectionRings(first, positions) is { } capRings ? new(frame, upper - lower, capRings) : null;
        if ((long)planar.Length * first.Count > MaximumWallChecks)
            return null;
        var boundary = new List<(Vector2d A, Vector2d B)>(first.Count);
        foreach (var (key, neighbors) in first)
        {
            AddSegment(key, neighbors.A);
            AddSegment(key, neighbors.B);
        }
        for (var i = 0; i < planar.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (OnLevel(i, lower) || OnLevel(i, upper))
                continue;
            var point = planar[i];
            if (!boundary.Any(edge => SegmentDistance(edge.A, edge.B, point) <= 3 * epsilon))
                return null;
        }
        var rings = ReadSectionRings(first, positions);
        return rings is null ? null : new(frame, upper - lower, rings);

        bool OnLevel(long index, double level) => Math.Abs(heights[index] - level) <= epsilon;

        void AddSegment(ProjectedCell a, ProjectedCell b)
        {
            if (a.CompareTo(b) < 0)
                boundary.Add((new(a.X * epsilon, a.Y * epsilon), new(b.X * epsilon, b.Y * epsilon)));
        }
    }

    private static void CountEdges(Dictionary<(uint, uint), int> edges, uint a, uint b, uint c)
    {
        Increment(Undirected(a, b));
        Increment(Undirected(b, c));
        Increment(Undirected(c, a));

        void Increment((uint, uint) edge) => edges[edge] = edges.GetValueOrDefault(edge) + 1;
    }

    private static Dictionary<ProjectedCell, Vector2d> ProjectCells(Vector2d[] planar, double epsilon, out ProjectedCell[] keys)
    {
        keys = new ProjectedCell[planar.Length];
        var positions = new Dictionary<ProjectedCell, Vector2d>();
        for (var i = 0; i < planar.Length; i++)
        {
            var point = planar[i];
            var cell = ((long)Math.Floor(point.X / epsilon), (long)Math.Floor(point.Y / epsilon));
            var canonical = cell;
            for (var dx = -1; dx <= 1; dx++)
            for (var dy = -1; dy <= 1; dy++)
            {
                var key = (cell.Item1 + dx, cell.Item2 + dy);
                if (positions.TryGetValue(key, out var known) && (point - known).Length <= epsilon)
                    canonical = key;
            }
            positions.TryAdd(canonical, point);
            keys[i] = canonical;
        }
        return positions;
    }

    private static SortedDictionary<ProjectedCell, (ProjectedCell A, ProjectedCell B)>? BuildSectionBoundary(
        Dictionary<(uint, uint), int> cap, ProjectedCell[] projection, Dictionary<ProjectedCell, Vector2d> positions, double epsilon)
    {
        var adjacent = new SortedDictionary<ProjectedCell, List<ProjectedCell>>();
        foreach (var ((a, b), count) in cap)
        {
            if (count == 2)
                continue;
            var (first, second) = (projection[a], projection[b]);
            if (count != 1 || first == second)
                return null;
            Connect(first, second);
            Connect(second, first);
        }
        if (adjacent.Count > MaximumSectionVertices || adjacent.Values.Any(neighbors => neighbors.Count != 2))
            return null;
        var graph = new SortedDictionary<ProjectedCell, (ProjectedCell A, ProjectedCell B)>();
        foreach (var (cell, list) in adjacent)
            graph.Add(cell, Ordered(list[0], list[1]));
        var pending = new Queue<ProjectedCell>(graph.Keys);
        while (pending.TryDequeue(out var cell))
        {
            if (!graph.TryGetValue(cell, out var pair))
                continue;
            var (a, b) = pair;
            if (a == b)
                return null;
            if (SegmentDistance(positions[a], positions[b], positions[cell]) > 3 * epsilon || graph[a].A == b || graph[a].B == b)
                continue;
            graph.Remove(cell);
            Replace(a, cell, b);
            Replace(b, cell, a);
        }
        return graph;

        void Connect(ProjectedCell from, ProjectedCell to)
        {
            if (!adjacent.TryGetValue(from, out var neighbors))
            {
                neighbors = [];
                adjacent.Add(from, neighbors);
            }
            neighbors.Add(to);
        }

        void Replace(ProjectedCell from, ProjectedCell removed, ProjectedCell to)
        {
            var (a, b) = graph[from];
            graph[from] = Ordered(a == removed ? b : a, to);
            pending.Enqueue(from);
        }
    }

    private static (ProjectedCell, ProjectedCell) Ordered(ProjectedCell a, ProjectedCell b) =>
        a.CompareTo(b) <= 0 ? (a, b) : (b, a);

    private static Vector2d[][]? ReadSectionRings(SortedDictionary<ProjectedCell, (ProjectedCell A, ProjectedCell B)> boundary,
        Dictionary<ProjectedCell, Vector2d> positions)
    {
        const int maximumLoops = 50;
        var rings = new List<Vector2d[]>();
        while (boundary.Count > 0)
        {
            if (rings.Count == maximumLoops)
                return null;
            var start = boundary.First().Key;
            var current = start;
            ProjectedCell? previous = null;
            var ring = new List<Vector2d>();
            do
            {
                if (!boundary.Remove(current, out var neighbors))
                    return null;
                ring.Add(positions[current]);
                var next = neighbors.A == previous ? neighbors.B : neighbors.A;
                previous = current;
                current = next;
            } while (current != start);
            if (ring.Count < 3)
                return null;
            rings.Add([.. ring]);
        }
        return [.. rings];
    }

    private static double SegmentDistance(Vector2d a, Vector2d b, Vector2d point)
    {
        var line = b - a;
        var t = a == b ? 0 : Math.Clamp((point - a).Dot(line) / line.LengthSquared, 0, 1);
        return (point - (a + line * t)).Length;
    }
}
