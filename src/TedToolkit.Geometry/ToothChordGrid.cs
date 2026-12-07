// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the bounded chord index and signed nearest queries in solidcore/src/teeth/mesh.rs.

using static TedToolkit.Geometry.ToothCurveSampling;

namespace TedToolkit.Geometry;

internal sealed class ToothChordGrid
{
    private const int MinimumResolution = 384;
    private readonly ToothBody _body;
    private readonly Point2d _low;
    private readonly Point2d _high;
    private readonly double _cell;
    private readonly int _columns;
    private readonly int _rows;
    private readonly int[] _starts;
    private readonly int[] _entries;

    internal ToothChordGrid(ToothBody body, double reach)
    {
        _body = body;
        var lowX = double.PositiveInfinity;
        var lowY = double.PositiveInfinity;
        var highX = double.NegativeInfinity;
        var highY = double.NegativeInfinity;
        foreach (var point in body.Boundary)
        {
            lowX = Math.Min(lowX, point.X);
            lowY = Math.Min(lowY, point.Y);
            highX = Math.Max(highX, point.X);
            highY = Math.Max(highY, point.Y);
        }
        _low = new(lowX, lowY);
        _high = new(highX, highY);

        var resolution = Math.Max(MinimumResolution, Math.Sqrt(2d * PointCount));
        var extent = Math.Max(highX - lowX, highY - lowY);
        var cell = Math.Max(reach, extent / resolution);
        var allowed = 6d * PointCount + 1_000_000;
        for (var cycle = 0; cycle < 2_100; cycle++)
        {
            var places = 0d;
            for (var i = 0; i < PointCount; i++)
                places += 2 * Math.Ceiling(Distance(GetPoint(i), GetPoint(i + 1)) / cell) + 2;
            if (!(places > allowed))
                break;
            cell *= 2;
        }
        _cell = cell;
        _columns = (int)Math.Clamp(Math.Floor((highX - lowX) / cell), 0, resolution) + 1;
        _rows = (int)Math.Clamp(Math.Floor((highY - lowY) / cell), 0, resolution) + 1;

        // List each chord once per cell. Stable packing preserves the original chord order in every cell.
        var placements = new List<(int Cell, int Chord)>();
        var chordCells = new List<int>();
        for (var i = 0; i < PointCount; i++)
        {
            var p = GetPoint(i);
            var q = GetPoint(i + 1);
            var chord = q.OffsetFrom(p);
            var steps = (int)Math.Clamp(Math.Ceiling(Distance(p, q) / cell), 1, allowed);
            chordCells.Clear();
            var from = GetCell(p);
            for (var step = 1; step <= steps; step++)
            {
                var to = GetCell(p.Along(chord, (double)step / steps));
                for (var column = Math.Min(from.Column, to.Column); column <= Math.Max(from.Column, to.Column); column++)
                for (var row = Math.Min(from.Row, to.Row); row <= Math.Max(from.Row, to.Row); row++)
                    chordCells.Add(row * _columns + column);
                from = to;
            }
            chordCells.Sort();
            var previous = -1;
            foreach (var index in chordCells)
            {
                if (index != previous)
                    placements.Add((index, i));
                previous = index;
            }
        }
        _starts = new int[_columns * _rows + 1];
        foreach (var (index, _) in placements)
            _starts[index + 1]++;
        for (var i = 1; i < _starts.Length; i++)
            _starts[i] += _starts[i - 1];
        var next = (int[])_starts.Clone();
        _entries = new int[placements.Count];
        foreach (var (index, chord) in placements)
            _entries[next[index]++] = chord;
    }

    internal long Work { get; private set; }
    internal int PointCount => _body.Boundary.Length;
    internal Point2d GetPoint(int index) => _body.GetPoint(index);

    internal ToothGap? FindNearest(Point2d point, double reach)
    {
        if (point.X < _low.X - reach || point.X > _high.X + reach || point.Y < _low.Y - reach || point.Y > _high.Y + reach)
            return null;
        var (column, row) = GetCell(point);
        var best = -1;
        var least = double.PositiveInfinity;
        var parameter = 0d;
        Work++;
        SearchCell(column, row);
        for (var r = Math.Max(0, row - 1); r <= Math.Min(_rows - 1, row + 1); r++)
        for (var c = Math.Max(0, column - 1); c <= Math.Min(_columns - 1, column + 1); c++)
            if ((c != column || r != row) && DistanceSquaredToCell(point, c, r) <= least)
                SearchCell(c, r);

        var distance = Math.Sqrt(least);
        if (best < 0 || distance > reach)
            return null;
        var start = GetPoint(best);
        var nearest = start.Along(GetPoint(best + 1).OffsetFrom(start), parameter);
        var inMaterial = IsInsideOutline(point, best, parameter) == (_body.MaterialSide == ToothMaterialSide.Inside);
        return new(inMaterial ? -distance : distance, nearest);

        void SearchCell(int c, int r)
        {
            foreach (var index in InCell(c, r))
            {
                Work++;
                var a = GetPoint(index);
                var chord = GetPoint(index + 1).OffsetFrom(a);
                var length = chord.LengthSquared;
                if (length == 0)
                    continue;
                var t = Math.Clamp(point.OffsetFrom(a).Dot(chord) / length, 0, 1);
                var squared = point.DistanceSquaredTo(a.Along(chord, t));
                if (best < 0 || squared < least)
                {
                    best = index;
                    least = squared;
                    parameter = t;
                }
            }
        }
    }

    internal void GetChordsAlong(Point2d start, Point2d end, List<int> chords)
    {
        chords.Clear();
        var enter = 0d;
        var leave = 1d;
        if (!Clip(start.X, end.X, _low.X - _cell, _high.X + _cell, ref enter, ref leave) ||
            !Clip(start.Y, end.Y, _low.Y - _cell, _high.Y + _cell, ref enter, ref leave))
            return;
        var direction = end.OffsetFrom(start);
        var from = start.Along(direction, enter);
        var to = start.Along(direction, leave);
        direction = to.OffsetFrom(from);
        var steps = (int)Math.Clamp(Math.Ceiling(Distance(from, to) / _cell), 1, 2d * (_columns + _rows) + 4);
        for (var i = 0; i <= steps; i++)
        {
            var (column, row) = GetCell(from.Along(direction, (double)i / steps));
            for (var r = Math.Max(0, row - 1); r <= Math.Min(_rows - 1, row + 1); r++)
            for (var c = Math.Max(0, column - 1); c <= Math.Min(_columns - 1, column + 1); c++)
                foreach (var index in InCell(c, r))
                    chords.Add(index);
        }
        Work += chords.Count + (long)steps;
        chords.Sort();
        var unique = 0;
        for (var i = 0; i < chords.Count; i++)
            if (unique == 0 || chords[i] != chords[unique - 1])
                chords[unique++] = chords[i];
        chords.RemoveRange(unique, chords.Count - unique);
    }

    private static bool Clip(double start, double end, double low, double high, ref double enter, ref double leave)
    {
        var direction = end - start;
        if (direction == 0)
            return low <= start && start <= high;
        var a = (low - start) / direction;
        var b = (high - start) / direction;
        enter = Math.Max(enter, Math.Min(a, b));
        leave = Math.Min(leave, Math.Max(a, b));
        return enter <= leave;
    }

    private (int Column, int Row) GetCell(Point2d point) =>
        ((int)Math.Clamp(Math.Floor((point.X - _low.X) / _cell), 0, _columns - 1),
         (int)Math.Clamp(Math.Floor((point.Y - _low.Y) / _cell), 0, _rows - 1));

    private ReadOnlySpan<int> InCell(int column, int row)
    {
        var index = row * _columns + column;
        return _entries.AsSpan(_starts[index], _starts[index + 1] - _starts[index]);
    }

    private double DistanceSquaredToCell(Point2d point, int column, int row)
    {
        var x = DistanceToInterval(point.X, _low.X, column, _columns);
        var y = DistanceToInterval(point.Y, _low.Y, row, _rows);
        return x * x + y * y;
    }

    private double DistanceToInterval(double coordinate, double low, int index, int count)
    {
        var from = low + index * _cell;
        var to = index + 1 >= count ? double.PositiveInfinity : from + _cell;
        return Math.Max(0, Math.Max(from - coordinate, coordinate - to));
    }

    private bool IsInsideOutline(Point2d point, int chord, double parameter)
    {
        var corner = GetPoint(chord);
        var normal = Normal(chord);
        if (parameter <= 0)
            normal = GetNonzeroNormal(chord + PointCount - 1, PointCount - 1) + normal;
        else if (parameter >= 1)
        {
            normal += GetNonzeroNormal(chord + 1, 1);
            corner = GetPoint(chord + 1);
        }
        return point.OffsetFrom(corner).Dot(normal) <= 0;
    }

    private Vector2d Normal(int chord)
    {
        var a = GetPoint(chord);
        var b = GetPoint(chord + 1);
        var direction = b.OffsetFrom(a);
        var length = Distance(a, b);
        return length > 0 ? new(direction.Y / length, -direction.X / length) : default;
    }

    private Vector2d GetNonzeroNormal(int chord, int step)
    {
        chord %= PointCount;
        for (var i = 0; i < PointCount; i++)
        {
            var normal = Normal(chord);
            if (normal != default)
                return normal;
            chord = (chord + step) % PointCount;
        }
        return default;
    }
}
