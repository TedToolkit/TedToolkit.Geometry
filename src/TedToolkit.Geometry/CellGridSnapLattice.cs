// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts lattice-line families, tile partition, and chord candidates in cell_grid/lattice.rs.

namespace TedToolkit.Geometry;

internal sealed class CellGridSnapLattice(CellGridShape shape, double size, double web, double pitch)
{
    private const double Sqrt3 = 1.7320508075688772;
    private const double Sqrt2 = 1.4142135623730951;
    private int DirectionCount => shape switch { CellGridShape.Hexagon => 6, CellGridShape.Square => 4, _ => 3 };
    private double DirectionStep => shape switch
    {
        CellGridShape.Hexagon => Math.PI / 6,
        CellGridShape.Square => Math.PI / 4,
        _ => Math.PI / 3,
    };

    internal int? GetDirection(Vector2d direction)
    {
        var step = DirectionStep;
        var angle = Math.Atan2(direction.Y, direction.X);
        var index = Math.Round(angle / step, MidpointRounding.AwayFromZero);
        if (!(Math.Abs(angle - index * step) <= 1e-7))
            return null;
        var count = 2 * DirectionCount;
        return ((int)index % count + count) % count;
    }

    internal Vector2d GetNormal(int index)
    {
        var (sine, cosine) = Math.SinCos(index * DirectionStep);
        return new(-sine, cosine);
    }

    internal double SnapUp(int index, double offset, double tolerance)
    {
        var (period, first, second) = GetFamily(index);
        var value = Offset(first);
        return second is { } phase ? Math.Min(value, Offset(phase)) : value;

        double Offset(double phase) => phase + period * Math.Ceiling((offset - phase - tolerance) / period);
    }

    internal bool IsOnLine(int index, double offset)
    {
        var (period, first, second) = GetFamily(index);
        return IsOnPhase(first) || second is { } phase && IsOnPhase(phase);

        bool IsOnPhase(double phase) =>
            Math.Abs(phase + Math.Round((offset - phase) / period, MidpointRounding.AwayFromZero) * period - offset)
                <= CellGridPiece.BoundaryTolerance;
    }

    internal CellGridSnapTemplates Partition(Point2d[] outline)
    {
        var chords = Chords();
        var area = CellGridSnapGeometry.Area(outline);
        List<Point2d[]> tiles = [outline];
        var candidates = new List<(Point2d[] Points, double Area)>();
        foreach (var (normal, offset) in chords)
        {
            var reverse = new Vector2d(-normal.X, -normal.Y);
            var divided = new List<Point2d[]>();
            foreach (var tile in tiles)
            {
                AddTile(CellGridSnapGeometry.Clip(tile, normal, offset));
                AddTile(CellGridSnapGeometry.Clip(tile, reverse, -offset));
            }
            tiles = divided;
            AddCandidate(CellGridSnapGeometry.Clip(outline, normal, offset));
            AddCandidate(CellGridSnapGeometry.Clip(outline, reverse, -offset));

            void AddTile(Point2d[] tile)
            {
                if (tile.Length >= 3 && CellGridSnapGeometry.Area(tile) > 1e-12 * area)
                    divided.Add(tile);
            }
        }
        return new(tiles.ToArray(), [outline, .. candidates.OrderByDescending(c => c.Area).Select(c => c.Points)]);

        void AddCandidate(Point2d[] candidate)
        {
            if (candidate.Length >= 3)
                candidates.Add((candidate, CellGridSnapGeometry.Area(candidate)));
        }
    }

    private List<(Vector2d Normal, double Offset)> Chords()
    {
        var chords = new List<(Vector2d Normal, double Offset)>();
        if (shape == CellGridShape.Hexagon)
        {
            var half = (size / Sqrt3) / 2;
            for (var i = 0; i < 6; i++)
            {
                var normal = GetNormal(i);
                if ((i & 1) == 0)
                    chords.Add((normal, 0));
                else
                {
                    chords.Add((normal, half));
                    chords.Add((normal, -half));
                }
            }
        }
        else if (shape == CellGridShape.Square)
        {
            chords.Add((GetNormal(1), 0));
            chords.Add((GetNormal(3), 0));
        }
        return chords;
    }

    private (double Period, double First, double? Second) GetFamily(int index)
    {
        var directions = DirectionCount;
        var k = index % directions;
        var (period, first, second) = BaseFamily(k);
        return index >= directions ? (period, -first, -second) : (period, first, second);
    }

    private (double Period, double First, double? Second) BaseFamily(int index)
    {
        var odd = (index & 1) != 0;
        if (shape == CellGridShape.Hexagon)
            return odd ? (pitch * Sqrt3 / 2, (size / Sqrt3) / 2, -(size / Sqrt3) / 2) : (pitch / 2, 0, null);
        if (shape == CellGridShape.Square)
            return odd ? (pitch / Sqrt2, 0, null) : (pitch, size / 2, -size / 2);
        var r = size / 2 + web / 2;
        var offset = index == 1 ? r : -r;
        return (3 * r, offset - web / 2, offset + web / 2);
    }
}

internal sealed record CellGridSnapTemplates(Point2d[][] Tiles, Point2d[][] Candidates);

internal static class CellGridSnapGeometry
{
    internal static int Next(int index, int count) => index + 1 == count ? 0 : index + 1;
    internal static int Previous(int index, int count) => index == 0 ? count - 1 : index - 1;

    internal static Point2d[] Clip(ReadOnlySpan<Point2d> polygon, Vector2d normal, double offset)
    {
        var output = new List<Point2d>(polygon.Length + 1);
        for (var i = 0; i < polygon.Length; i++)
        {
            var a = polygon[i];
            var b = polygon[Next(i, polygon.Length)];
            var da = normal.X * a.X + normal.Y * a.Y - offset;
            var db = normal.X * b.X + normal.Y * b.Y - offset;
            if (da >= 0)
                Append(a);
            if ((da >= 0) != (db >= 0))
                Append(a.Along(b.OffsetFrom(a), da / (da - db)));
        }
        if (output.Count > 1 && output[0].DistanceTo(output[^1]) <= 1e-12)
            output.RemoveAt(output.Count - 1);
        return output.ToArray();

        void Append(Point2d point)
        {
            if (output.Count == 0 || output[^1].DistanceTo(point) > 1e-12)
                output.Add(point);
        }
    }

    internal static double Area(ReadOnlySpan<Point2d> polygon)
    {
        var origin = polygon[0];
        var result = 0d;
        for (var i = 1; i + 1 < polygon.Length; i++)
            result += polygon[i].OffsetFrom(origin).Cross(polygon[i + 1].OffsetFrom(origin));
        return .5 * result;
    }

    internal static Point2d Centroid(Point2d[] polygon)
    {
        var origin = polygon[0];
        var area = 0d;
        var x = 0d;
        var y = 0d;
        for (var i = 0; i < polygon.Length; i++)
        {
            var a = polygon[i].OffsetFrom(origin);
            var b = polygon[Next(i, polygon.Length)].OffsetFrom(origin);
            var w = a.Cross(b);
            area += w;
            x += (a.X + b.X) * w;
            y += (a.Y + b.Y) * w;
        }
        return Math.Abs(area) < 1e-300
            ? new(polygon.Average(p => p.X), polygon.Average(p => p.Y))
            : new(origin.X + x / (3 * area), origin.Y + y / (3 * area));
    }

    internal static Point2d? IntersectLines(Vector2d a, double c, Vector2d b, double d)
    {
        var det = a.Cross(b);
        return Math.Abs(det) < 1e-12 ? null : new((c * b.Y - d * a.Y) / det, (a.X * d - b.X * c) / det);
    }
}
