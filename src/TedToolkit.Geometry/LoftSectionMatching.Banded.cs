// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the corner-anchored large-loop band in solidcore/src/sweep/loft_sections.rs.

namespace TedToolkit.Geometry;

public static partial class LoftSectionMatching
{
    private static LoftWalk? FindLoftWalk(LoftGrid grid, bool anchored, CancellationToken cancellationToken) =>
        (long)(grid.A.Count + 1) * (grid.B.Count + 1) <= LoftGridCells
            ? BestLoftWalk(grid, cancellationToken)
            : BandedLoftWalk(grid, anchored, cancellationToken);

    private static LoftWalk? BandedLoftWalk(LoftGrid grid, bool anchored, CancellationToken cancellationToken)
    {
        int m = grid.A.Count, n = grid.B.Count;
        var halfWidth = (Math.Max(0, LoftGridCells - 2 * n) / (m + 1) - 1) / 2;
        if (halfWidth <= 0)
            return null;

        var center = LoftBandCentres(grid, anchored, cancellationToken);
        var start = center[0];
        LoftWalk? last = null;
        var lower = new int[m + 1];
        var upper = new int[m + 1];
        for (var pass = 0; pass < 8; pass++)
        {
            for (var i = 0; i <= m; i++)
            {
                var c = center[i];
                var before = i > 0 ? center[i - 1] : c;
                var after = i < m ? center[i + 1] : c;
                lower[i] = Math.Max(start, Math.Min(c, before) - halfWidth);
                upper[i] = Math.Min(start + n, Math.Max(c, after) + halfWidth);
            }
            last = WalkLoftGrid(grid, start, lower, upper, cancellationToken);
            var (low, high) = last.Bounds(m);
            var held = false;
            for (var i = 0; i <= m; i++)
            {
                held |= low[i] == lower[i] && lower[i] > start || high[i] == upper[i] && upper[i] < start + n;
                center[i] = low[i] + (high[i] - low[i]) / 2;
            }
            if (!held)
                break;
        }
        return last;
    }

    private static int[] LoftBandCentres(LoftGrid grid, bool anchored, CancellationToken cancellationToken)
    {
        int m = grid.A.Count, n = grid.B.Count;
        var anchors = anchored ? LoftCornerPairs(grid, cancellationToken) : [];
        var center = new int[m + 1];
        if (anchors.Count == 0)
        {
            var start = 0;
            var least = grid.Pair(0, 0);
            for (var i = 1; i < n; i++)
            {
                var cost = grid.Pair(0, i);
                if (cost < least)
                    (least, start) = (cost, i);
            }
            ShareColumns(grid, 0, m, start, start + n, center);
            center[m] = start + n;
            return center;
        }

        var floor = n;
        for (var i = 0; i < anchors.Count; i++)
        {
            var (row, column) = anchors[i];
            column += n;
            while (column < floor)
                column += n;
            anchors[i] = (row, column);
            floor = column + 1;
        }
        var first = anchors[0];
        var columns = new int[m];
        for (var i = 0; i < anchors.Count; i++)
        {
            var (a, b) = anchors[i];
            var next = i + 1 < anchors.Count ? anchors[i + 1] : (first.A + m, first.B + n);
            ShareColumns(grid, a, next.Item1, b, next.Item2, columns.AsSpan(a - first.A));
        }
        for (var i = 0; i < m; i++)
        {
            var position = columns[(i + m - first.A) % m];
            center[i] = i < first.A ? position - n : position;
        }
        center[m] = center[0] + n;
        var shift = center[0] / n * n;
        for (var i = 0; i <= m; i++)
            center[i] -= shift;
        return center;
    }

    private static List<(int A, int B)> LoftCornerPairs(LoftGrid grid, CancellationToken cancellationToken)
    {
        var a = Corners(grid.A);
        var b = Corners(grid.B);
        var pairs = new List<(int A, int B)>();
        if (a.Length < 3 || b.Length < 3)
            return pairs;
        LoftWalk? walk;
        try
        {
            var simplified = new LoftGrid(Chordal(grid.A, a), Chordal(grid.B, b));
            walk = FindLoftWalk(simplified, anchored: false, cancellationToken);
        }
        catch (ArithmeticException)
        {
            return pairs;
        }
        if (walk is null)
            return pairs;
        var (i, j) = (0, walk.Start);
        foreach (var step in walk.Steps)
        {
            if (step == LoftStep.Pair)
                pairs.Add((a[i], b[j % b.Length]));
            if (step != LoftStep.OnlyB)
                i++;
            if (step != LoftStep.OnlyA)
                j++;
        }
        return pairs;

        static int[] Corners(LoftSide side) =>
            [.. Enumerable.Range(0, side.Count).Where(i => LoftTurn(side.Previous[i], side.Next[i]) > .1)];

        static LoftSide Chordal(LoftSide side, int[] corners)
        {
            var chords = new LoftTracePiece[corners.Length];
            for (var k = 0; k < chords.Length; k++)
            {
                var start = side.Segments[corners[k]].Geometry.Start;
                var end = side.Segments[corners[(k + 1) % chords.Length]].Geometry.Start;
                chords[k] = new(new ProfileLine(start, end), start.DistanceTo(end), []);
            }
            return new(chords, side.Frame);
        }
    }

    private static void ShareColumns(LoftGrid grid, int firstRow, int lastRow, int firstColumn, int lastColumn, Span<int> columns)
    {
        int m = grid.A.Count, n = grid.B.Count;
        var aLength = 0d;
        var bLength = 0d;
        for (var i = firstRow; i < lastRow; i++)
            aLength += grid.A.Segments[i % m].Length;
        for (var j = firstColumn; j < lastColumn; j++)
            bLength += grid.B.Segments[j % n].Length;
        var a = 0d;
        var b = 0d;
        var column = firstColumn;
        for (var i = firstRow; i < lastRow; i++)
        {
            var share = aLength > 0 ? a / aLength : 0;
            while (column < lastColumn)
            {
                var next = b + grid.B.Segments[column % n].Length;
                var oldGap = Math.Abs((bLength > 0 ? b / bLength : 0) - share);
                var newGap = Math.Abs((bLength > 0 ? next / bLength : 0) - share);
                if (newGap > oldGap)
                    break;
                b = next;
                column++;
            }
            columns[i - firstRow] = column;
            a += grid.A.Segments[i % m].Length;
        }
    }
}
