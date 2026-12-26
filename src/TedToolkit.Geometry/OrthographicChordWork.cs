// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-hlr/src/hlr.rs::crossings_past_of, crowd_of and lying_of.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

// A true line contributes exactly one screen chord with zero sag. The same work limits
// therefore apply before we intersect the original curves. A sampled or curved track
// changes the whole grid, so a subset of a mixed scene cannot establish either refusal.
internal static class OrthographicChordWork
{
    private const int GridLimit = 50_000_000;
    private const int PairLimit = 500_000_000;
    private const int Crowded = 32;

    internal static void Check(List<OrthographicOcclusionTrack> tracks, Frame3d frame, double scale,
        List<Bounds2d>? wanted, ImmutableArray<bool> draw, Point2d shift, CancellationToken token)
    {
        token.ThrowIfCancellationRequested();
        // Even a full grid per line cannot reach either ceiling for a small drawing.
        if (tracks.Count < 256)
            return;
        var lines = new List<Chord>(tracks.Count);
        var bounds = Bounds2d.Empty;
        foreach (var track in tracks)
        {
            token.ThrowIfCancellationRequested();
            var (curve, interval) = track.Source;
            if (curve is not (LineSegment3d or Line3d) || track.SampledDeviation != 0)
                return;
            var a = frame.DropToPlane(curve.Evaluate(interval.Min));
            var b = frame.DropToPlane(curve.Evaluate(interval.Max));
            if (!(double.IsFinite(a.X) && double.IsFinite(a.Y) && double.IsFinite(b.X) && double.IsFinite(b.Y)))
                return;
            var box = new Bounds2d(a, b);
            if (wanted is not null && track.Body is { } owner && !draw[owner] && !MeetsWanted(box, wanted))
                continue;
            bounds = bounds.Include(a).Include(b);
            lines.Add(new(a, b, box));
        }
        if (lines.Count < 256)
            return;
        Count(lines, bounds, scale, token);

        // The placement boxes precede centering. Line endpoints are already centered.
        // Muted curves near any wanted body's box remain candidates even when neither
        // side will later request cuts. Every body still participates in depth queries.
        bool MeetsWanted(Bounds2d box, List<Bounds2d> areas)
        {
            var original = new Bounds2d(box.Min.X + shift.X, box.Min.Y + shift.Y,
                box.Max.X + shift.X, box.Max.Y + shift.Y);
            foreach (var area in areas)
            {
                token.ThrowIfCancellationRequested();
                if (!area.IsDisjointFrom(original))
                    return true;
            }
            return false;
        }
    }

    private static void Count(List<Chord> lines, Bounds2d bounds, double scale, CancellationToken token)
    {
        var size = Math.Min(512, (int)Math.Ceiling(Math.Sqrt(lines.Count)));
        var grid = new Grid(bounds.Min, Math.Max(bounds.Width / size, 1e-12),
            Math.Max(bounds.Height / size, 1e-12), size);
        var margin = 1e-9 * scale;
        var boxes = new Cells[lines.Count];
        long entries = 0;
        for (var i = 0; i < lines.Count; i++)
        {
            if ((i & 255) == 0)
                token.ThrowIfCancellationRequested();
            var cells = boxes[i] = grid.Locate(lines[i].Box.Expand(margin));
            entries += cells.Area;
            if (entries > GridLimit)
                throw new OrthographicSceneLimitException(OrthographicSceneLimit.CrossingGrid, GridLimit);
        }
        if (entries * (lines.Count - 1) / 2 <= PairLimit)
            return;

        var groups = GroupLines(lines, scale, token);
        // Keep one row at a time so memory stays bounded even at the grid limit.
        var row = new List<int>[size];
        for (var i = 0; i < size; i++)
            row[i] = [];
        var counts = new int[lines.Count];
        long pairs = 0;
        for (var y = 0; y < size; y++)
        {
            token.ThrowIfCancellationRequested();
            foreach (var cell in row)
                cell.Clear();
            for (var i = 0; i < boxes.Length; i++)
            {
                var box = boxes[i];
                if (y < box.Bottom || y > box.Top)
                    continue;
                for (var x = box.Left; x <= box.Right; x++)
                    row[x].Add(i);
            }
            for (var x = 0; x < size; x++)
            {
                var cell = row[x];
                if (cell.Count < 2)
                    continue;
                token.ThrowIfCancellationRequested();
                pairs += CountCell(cell, lines, boxes, groups, counts, grid, x, y, margin, token);
                if (pairs > PairLimit)
                    throw new OrthographicSceneLimitException(OrthographicSceneLimit.CrossingPairs, PairLimit);
            }
        }
    }

    // The native bucket uses the first, middle and final stations. With one chord
    // the first two are identical. Keep direction and the first representative.
    private static int[] GroupLines(List<Chord> lines, double scale, CancellationToken token)
    {
        var quantum = 1e-6 * Math.Max(scale, 1e-300);
        var near = .5e-9 * scale;
        var firsts = new Dictionary<(long, long, long, long), List<int>>();
        var groups = new int[lines.Count];
        for (var i = 0; i < lines.Count; i++)
        {
            if ((i & 255) == 0)
                token.ThrowIfCancellationRequested();
            var (a, b, _) = lines[i];
            var key = (Bucket(a.X), Bucket(a.Y), Bucket(b.X), Bucket(b.Y));
            if (!firsts.TryGetValue(key, out var representatives))
                firsts.Add(key, representatives = []);
            groups[i] = i;
            foreach (var index in representatives)
            {
                if (lines[index].Start.DistanceTo(a) <= near && lines[index].End.DistanceTo(b) <= near)
                {
                    groups[i] = index;
                    break;
                }
            }
            if (groups[i] == i)
                representatives.Add(i);
        }
        return groups;

        long Bucket(double value) => (long)Math.Round(value / quantum, MidpointRounding.AwayFromZero);
    }

    private static long CountCell(List<int> cell, List<Chord> lines, Cells[] boxes, int[] groups, int[] counts,
        Grid grid, int x, int y, double margin, CancellationToken token)
    {
        // Only the largest repeated group skips its own partners in this cell.
        // Its other partners are charged before the fine grid filters them.
        var largest = 1;
        var dominant = -1;
        var inside = 0;
        foreach (var index in cell)
        {
            if (boxes[index].Area == 1)
                inside++;
            var group = groups[index];
            var count = ++counts[group];
            if (count > largest || count == largest && group < dominant)
                (largest, dominant) = (count, group);
        }
        foreach (var index in cell)
            counts[groups[index]] = 0;
        var all = Pairs(cell.Count) - Pairs(largest);
        if (cell.Count <= Crowded || inside == 0 || all == 0)
            return all;

        var size = Math.Min(256, (int)Math.Ceiling(Math.Sqrt(inside)));
        var origin = new Point2d(grid.Origin.X + x * grid.Width, grid.Origin.Y + y * grid.Height);
        var fine = new Grid(origin, grid.Width / size, grid.Height / size, size);
        var entries = 0;
        var visits = 0L;
        var wide = 0;
        var same = 0;
        var bins = new Occupancy[size * size];
        for (var k = cell.Count - 1; k >= 0; k--)
        {
            if ((k & 1023) == 0)
                token.ThrowIfCancellationRequested();
            var index = cell[k];
            var listed = groups[index] == dominant;
            if (listed)
            {
                visits += cell.Count - k - 1 - same;
                same++;
            }
            if (boxes[index].Area > 1)
            {
                if (!listed)
                    visits += cell.Count - k - 1;
                wide++;
                continue;
            }
            var own = fine.Locate(lines[index].Box.Expand(margin));
            entries += own.Area;
            if (entries > inside * 16)
                return all;
            if (!listed)
                visits += wide;

            // Count each pair in the first common fine cell. When the current
            // box extends here from the left, the partner must start in this
            // column. The same rule holds for rows. Count later partners from
            // four histograms instead of materializing dense candidate lists.
            for (var row = own.Bottom; row <= own.Top; row++)
                for (var column = own.Left; column <= own.Right; column++)
                {
                    ref var bin = ref bins[row * size + column];
                    var left = column == own.Left;
                    var bottom = row == own.Bottom;
                    if (!listed)
                        visits += (left, bottom) switch
                        {
                            (true, true) => bin.Total,
                            (true, false) => bin.Bottom,
                            (false, true) => bin.Left,
                            _ => bin.Corner,
                        };
                    bin.Total++;
                    if (left) bin.Left++;
                    if (bottom) bin.Bottom++;
                    if (left && bottom) bin.Corner++;
                }
        }
        return visits;

        static long Pairs(int n) => (long)n * (n - 1) / 2;
    }

    private struct Occupancy
    {
        internal int Total;
        internal int Left;
        internal int Bottom;
        internal int Corner;
    }

    private readonly record struct Chord(Point2d Start, Point2d End, Bounds2d Box);

    private readonly record struct Cells(int Left, int Bottom, int Right, int Top)
    {
        internal int Area => (Right - Left + 1) * (Top - Bottom + 1);
    }

    private readonly record struct Grid(Point2d Origin, double Width, double Height, int Size)
    {
        internal Cells Locate(Bounds2d box) => new(
            Index(box.Min.X, Origin.X, Width), Index(box.Min.Y, Origin.Y, Height),
            Index(box.Max.X, Origin.X, Width), Index(box.Max.Y, Origin.Y, Height));

        private int Index(double value, double minimum, double step) =>
            (int)Math.Clamp(Math.Floor((value - minimum) / step), 0, Size - 1);
    }
}
