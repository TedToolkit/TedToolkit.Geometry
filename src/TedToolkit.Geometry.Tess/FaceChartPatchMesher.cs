// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts plan_pieces and graded in solidcore-tess/src/mesher/mod.rs.

using Side = TedToolkit.Geometry.Tess.PlanarTriangulation.Side;
using Triangle = TedToolkit.Geometry.Tess.PlanarTriangulation.ChartTriangle;

namespace TedToolkit.Geometry.Tess;

internal static class FaceChartPatchMesher
{
    internal static FaceChartGrid? TryCreate(List<Point2d> boundary, int[][] loops, Point3d[] fixedPoints,
        double[] u, double[] v, Vector2d speed, double length, bool flat, int budget,
        Func<Point2d, Point2d, bool> fine, Func<Point2d, Point3d?> evaluate,
        Func<List<Point2d>, Point3d[], int[][], int, FaceChartGrid?> refine)
    {
        var seed = Math.Min(length, Math.Min(MedianGap(u, speed.X), MedianGap(v, speed.Y)));
        var segments = FaceChartCollars.Create(boundary, loops, speed, seed, flat);
        if (segments is null || FaceChartPieces.Cut(boundary, loops, segments, speed,
            (a, b, sa, sb) => Graded(a, b, sa, sb, seed, speed, fine), budget) is not { } layout)
            return null;
        if (layout.Pieces.Length < 2)
            return null;
        Point2d[] chart = [.. boundary, .. layout.CutPoints];
        var positions = new Point3d[chart.Length];
        fixedPoints.CopyTo(positions, 0);
        for (var i = boundary.Count; i < chart.Length; i++)
        {
            if (evaluate(chart[i]) is not { } point)
                return null;
            positions[i] = point;
        }

        var boundarySides = new Dictionary<Side, int>();
        foreach (var loop in loops)
            for (var i = 0; i < loop.Length; i++)
            {
                var side = Side.Of(loop[i], loop[(i + 1) % loop.Length]);
                boundarySides[side] = boundarySides.GetValueOrDefault(side) + 1;
            }

        var extra = new List<Point2d>(layout.CutPoints);
        var triangles = new List<Triangle>();
        foreach (var piece in layout.Pieces)
        {
            int[] ids = [.. piece.Ring, .. piece.Holes.SelectMany(hole => hole)];
            var local = Array.ConvertAll(ids, i => chart[i]);
            var regions = new int[piece.Holes.Length + 1][];
            regions[0] = Enumerable.Range(0, piece.Ring.Length).ToArray();
            var offset = piece.Ring.Length;
            for (var i = 0; i < piece.Holes.Length; i++)
            {
                var count = piece.Holes[i].Length;
                regions[i + 1] = Enumerable.Range(offset, count).ToArray();
                offset += count;
            }

            var remaining = budget - extra.Count;
            FaceChartGrid? mesh = null;
            if (piece.Holes.Length == 0 && remaining > 0)
            {
                var spatial = Array.ConvertAll(ids, i => positions[i]);
                mesh = CoonsFaceGrid.TryCreate(local, spatial, speed, remaining, length);
                if (mesh is null)
                {
                    var corners = CutCorners(piece.Ring, boundarySides);
                    if (corners is [var a, var b, var c, var d])
                        mesh = CoonsFaceGrid.TryCreateAt(local, spatial, (a, b, c, d), remaining, length);
                    if (mesh is null && CompletedCorners(local, speed, regions[0]) is [var p, var q, var r, var s])
                        mesh = CoonsFaceGrid.TryCreateAt(local, spatial, (p, q, r, s), remaining, length);
                    mesh ??= CoonsFaceGrid.TryCreateBest(local, spatial, speed, remaining, length);
                }
                if (mesh is { } coons && coons.Interior.Length > remaining)
                    mesh = null;
            }
            var points = local.ToList();
            if (mesh is null)
            {
                var bounds = Bounds(local);
                if (bounds.Width > 0 && bounds.Height > 0 && remaining > 0)
                    mesh = TrimmedFaceGrid.TryCreate(points, regions, Clip(u, bounds.U), Clip(v, bounds.V), speed,
                        maximumPoints: remaining);
            }
            if (mesh is null && remaining > 0)
                mesh = refine(points, Array.ConvertAll(ids, i => positions[i]), regions, remaining);
            if (mesh is null)
            {
                if (PlanarTriangulation.Triangulate(points, regions) is not { } fallback)
                    return null;
                mesh = new([], fallback);
            }
            var firstExtra = boundary.Count + extra.Count;
            foreach (var (a, b, c) in mesh.Triangles)
                triangles.Add(new(Map(a), Map(b), Map(c)));
            extra.AddRange(mesh.Interior);

            int Map(int index) => index < ids.Length ? ids[index] : firstExtra + index - ids.Length;
        }

        return HasSharedBoundary(triangles, boundarySides) ? new([.. extra], [.. triangles]) : null;
    }

    private static double MedianGap(double[] lines, double speed)
    {
        var gaps = new List<double>(lines.Length);
        for (var i = 1; i < lines.Length; i++)
        {
            var gap = (lines[i] - lines[i - 1]) * speed;
            if (gap > 0)
                gaps.Add(gap);
        }
        gaps.Sort();
        return gaps.Count == 0 ? double.PositiveInfinity : gaps[gaps.Count / 2];
    }

    private static double[] Graded(Point2d a, Point2d b, double first, double last, double target, Vector2d speed,
        Func<Point2d, Point2d, bool> fine)
    {
        var direction = b.OffsetFrom(a);
        var length = double.Hypot(direction.X * speed.X, direction.Y * speed.Y);
        first = Cap(first);
        last = Cap(last);
        var lines = new List<double> { 0 };
        if (double.IsFinite(length) && length > Math.Max(first, last) && first > 0 && last > 0)
        {
            var ratio = (length - first) / (length - last);
            if (Math.Abs(ratio - 1) < 1e-3 || !(ratio > 0 && double.IsFinite(ratio)))
            {
                var count = ClampCount(length / (.5 * (first + last)));
                for (var i = 1; i < count; i++)
                    lines.Add((double)i / count);
            }
            else
            {
                var count = ClampCount(1 + Math.Log(last / first) / Math.Log(ratio));
                var gaps = Enumerable.Range(0, count).Select(i => first * Math.Pow(ratio, i)).ToArray();
                var total = gaps.Sum();
                var at = 0d;
                for (var i = 0; i + 1 < gaps.Length; i++)
                {
                    at += gaps[i] * length / total;
                    lines.Add(at / length);
                }
            }
        }
        lines.Add(1);
        for (var round = 0; round < 12; round++)
        {
            var next = new List<double>(lines.Count * 2);
            for (var i = 1; i < lines.Count; i++)
            {
                var (from, to) = (lines[i - 1], lines[i]);
                next.Add(from);
                if (!fine(a.Along(direction, from), a.Along(direction, to)))
                    next.Add(.5 * (from + to));
            }
            next.Add(1);
            if (next.Count == lines.Count)
                break;
            lines = next;
            if (lines.Count > 4096)
                break;
        }
        return [.. lines.Where(t => t is > 0 and < 1)];

        double Cap(double value) => double.IsFinite(value) && value > 0
            ? Math.Min(value, target)
            : target > 0 ? target : length;
        static int ClampCount(double count) => (int)Math.Clamp(Math.Round(count, MidpointRounding.AwayFromZero), 1, 4096);
    }

    private static int[] CutCorners(int[] ring, Dictionary<Side, int> boundary)
    {
        var switches = new List<int>(4);
        var wasCut = !boundary.ContainsKey(Side.Of(ring[^1], ring[0]));
        for (var i = 0; i < ring.Length; i++)
        {
            var cut = !boundary.ContainsKey(Side.Of(ring[i], ring[(i + 1) % ring.Length]));
            if (cut != wasCut)
                switches.Add(i);
            wasCut = cut;
        }
        return [.. switches];
    }

    private static int[]? CompletedCorners(Point2d[] points, Vector2d speed, int[] ring)
    {
        var scaled = Array.ConvertAll(points, p => new Point2d(p.X * speed.X, p.Y * speed.Y));
        return FaceChartCollars.Supports(scaled, ring, Bounds(scaled));
    }

    private static Bounds2d Bounds(Point2d[] chart) => new(chart.Min(p => p.X), chart.Min(p => p.Y),
        chart.Max(p => p.X), chart.Max(p => p.Y));

    private static double[] Clip(double[] lines, ParameterInterval interval) =>
        [interval.Min, .. lines.Where(x => x > interval.Min && x < interval.Max), interval.Max];

    private static bool HasSharedBoundary(List<Triangle> triangles, Dictionary<Side, int> boundaries)
    {
        var uses = new Dictionary<Side, (int Count, int Direction)>();
        foreach (var (a, b, c) in triangles)
        {
            Add(a, b);
            Add(b, c);
            Add(c, a);
        }
        foreach (var (side, count) in boundaries)
            if (uses.GetValueOrDefault(side).Count != count)
                return false;
        foreach (var (side, use) in uses)
            if (boundaries.GetValueOrDefault(side) != 1 && (use.Count != 2 || use.Direction != 0))
                return false;
        return true;

        void Add(int a, int b)
        {
            var side = Side.Of(a, b);
            var (count, direction) = uses.GetValueOrDefault(side);
            uses[side] = (count + 1, direction + (a < b ? 1 : -1));
        }
    }
}
