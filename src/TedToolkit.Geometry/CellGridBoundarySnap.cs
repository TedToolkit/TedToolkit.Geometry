// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's cell_grid/snap.rs.

namespace TedToolkit.Geometry;

internal static partial class CellGridBoundarySnap
{
    private const double Epsilon = CellGridPiece.BoundaryTolerance;
    private const string Collapsed = "collapses when snapped";
    private readonly record struct Line(int Index, Vector2d Direction, Vector2d Normal, double Offset);
    private readonly record struct Item(CellGridPiece Piece, Line? Snapped);

    internal static CellGridContour Apply(CellGridContour loop, CellGridSnapLattice lattice, bool enabled, int inset,
        CancellationToken cancellationToken, out string? warning)
    {
        warning = null;
        if (enabled && !loop.HasCurvedChords)
        {
            var snapped = Snap(loop, lattice, inset, cancellationToken, out warning);
            if (snapped is not null)
                return snapped;
        }
        var marked = Array.ConvertAll(loop.Pieces, piece =>
        {
            if (piece.IsArc || lattice.GetDirection(piece.End.OffsetFrom(piece.Start)) is not { } direction)
                return piece;
            var n = lattice.GetNormal(direction);
            return piece with { IsLatticeLine = lattice.IsOnLine(direction, Project(n, piece.Start)) &&
                lattice.IsOnLine(direction, Project(n, piece.End)) };
        });
        return new(marked, loop.HasCurvedChords);
    }

    private static CellGridContour? Snap(CellGridContour loop, CellGridSnapLattice lattice, int inset,
        CancellationToken cancellationToken, out string? warning)
    {
        var pieces = MergeStraightRuns(loop.Pieces);
        warning = "is degenerate";
        if (pieces.Count < 2)
            return null;
        var items = new List<Item>(pieces.Count);
        foreach (var piece in pieces)
        {
            cancellationToken.ThrowIfCancellationRequested();
            Line? snapped = null;
            if (!piece.IsArc && lattice.GetDirection(piece.End.OffsetFrom(piece.Start)) is { } k)
            {
                var n = lattice.GetNormal(k);
                var offset = lattice.SnapUp(k, Project(n, piece.Midpoint), Epsilon);
                for (var i = 0; i < inset; i++)
                    offset = lattice.SnapUp(k, offset, -Epsilon);
                snapped = new(k, new(n.Y, -n.X), n, offset);
            }
            items.Add(new(piece, snapped));
        }
        warning = null;
        if (items.All(item => item.Snapped is null))
            return null;

        warning = Collapsed;
        var vertices = GetVertices(items, cancellationToken);
        if (vertices is null)
            return null;
        var output = new CellGridPiece[vertices.Length];
        for (var i = 0; i < output.Length; i++)
        {
            var a = vertices[i];
            var b = vertices[CellGridSnapGeometry.Next(i, vertices.Length)];
            if (items[i].Snapped is not null)
                output[i] = new(a, b, IsLatticeLine: true);
            else if (Refit(items[i].Piece, a, b) is { } piece)
                output[i] = piece;
            else
                return null;
        }
        if (!IsSimple(output, cancellationToken))
        {
            warning = "self-intersects when snapped";
            return null;
        }
        var moved = new CellGridContour(output);
        if ((moved.Area > 0) != (loop.Area > 0))
            return null;
        warning = null;
        return moved;
    }

    private static Point2d[]? GetVertices(List<Item> items, CancellationToken cancellationToken)
    {
        while (true)
        {
            cancellationToken.ThrowIfCancellationRequested();
            MergeSameLine(items);
            var n = items.Count;
            if (n < 2 || n == 2 && items.All(item => item.Snapped is not null))
                return null;
            var vertices = new Point2d[n];
            for (var i = 0; i < n; i++)
            {
                var previous = items[CellGridSnapGeometry.Previous(i, n)];
                if (GetJoint(previous, items[i]) is not { } point ||
                    !double.IsFinite(point.X) || !double.IsFinite(point.Y))
                    return null;
                vertices[i] = point;
            }
            var collapsed = -1;
            for (var i = 0; i < n; i++)
            {
                if (items[i].Snapped is not { } line)
                    continue;
                var length = vertices[CellGridSnapGeometry.Next(i, n)].OffsetFrom(vertices[i]).Dot(line.Direction);
                if (length < -Epsilon)
                    return null;
                if (length <= Epsilon && collapsed < 0)
                    collapsed = i;
            }
            if (collapsed < 0)
                return vertices;
            items.RemoveAt(collapsed);
        }
    }

    private static void MergeSameLine(List<Item> items)
    {
        var count = 0;
        for (var i = 0; i < items.Count; i++)
        {
            var item = items[i];
            if (count == 0 || !Same(items[count - 1], item))
                items[count++] = item;
        }
        while (count > 2 && Same(items[0], items[count - 1]))
            count--;
        items.RemoveRange(count, items.Count - count);

        static bool Same(Item a, Item b) => a.Snapped is { } x && b.Snapped is { } y &&
            x.Index == y.Index && Math.Abs(x.Offset - y.Offset) <= Epsilon;
    }

    private static Point2d? GetJoint(Item previous, Item next)
    {
        var near = next.Piece.Start;
        if (previous.Snapped is { } a)
            return next.Snapped is { } b
                ? CellGridSnapGeometry.IntersectLines(a.Normal, a.Offset, b.Normal, b.Offset)
                : MeetFixed(a, next.Piece, near);
        return next.Snapped is { } line ? MeetFixed(line, previous.Piece, near) : near;
    }

    private static Point2d? MeetFixed(Line line, CellGridPiece piece, Point2d near)
    {
        if (!piece.IsArc)
        {
            var d = piece.DirectionAt(near);
            if (d == default)
                return null;
            var normal = new Vector2d(-d.Y, d.X);
            return CellGridSnapGeometry.IntersectLines(line.Normal, line.Offset, normal, Project(normal, piece.Start));
        }
        var foot = piece.Center.Along(line.Normal, line.Offset - Project(line.Normal, piece.Center));
        var offset = foot.DistanceTo(piece.Center);
        var halfSquared = piece.Radius * piece.Radius - offset * offset;
        if (!(halfSquared >= 0))
            return null;
        var half = Math.Sqrt(halfSquared);
        var a = foot.Along(line.Direction, half);
        var b = foot.Along(line.Direction, -half);
        return a.DistanceTo(near) <= b.DistanceTo(near) ? a : b;
    }

    private static CellGridPiece? Refit(CellGridPiece piece, Point2d a, Point2d b)
    {
        if (!piece.IsArc)
            return piece with { Start = a, End = b };
        if (a.DistanceTo(piece.Start) <= Epsilon && b.DistanceTo(piece.End) <= Epsilon)
            return piece;
        var start = AngleAt(piece.Center, a);
        var end = AngleAt(piece.Center, b);
        var sweep = piece.Sweep >= 0 ? CellGridPiece.PositiveAngle(end - start) : -CellGridPiece.PositiveAngle(start - end);
        return Math.Abs(sweep) is > Epsilon and < Math.Tau - Epsilon
            ? piece with { Start = a, End = b, StartAngle = start, Sweep = sweep } : null;
    }

    private static List<CellGridPiece> MergeStraightRuns(CellGridPiece[] pieces)
    {
        var result = new List<CellGridPiece>(pieces.Length);
        var firstArc = Array.FindIndex(pieces, piece => piece.IsArc);
        var start = Math.Max(0, firstArc);
        for (var k = 0; k < pieces.Length; k++)
        {
            var piece = pieces[(start + k) % pieces.Length];
            if (piece.IsArc)
            {
                result.Add(piece);
                continue;
            }
            if (piece.Length <= Epsilon)
                continue;
            while (result.Count > 0 && !result[^1].IsArc && CanMerge(result[^1], piece))
            {
                piece = piece with { Start = result[^1].Start };
                result.RemoveAt(result.Count - 1);
            }
            result.Add(piece);
        }
        if (firstArc < 0)
        {
            while (result.Count > 2 && CanMerge(result[^1], result[0]))
            {
                result[0] = result[0] with { Start = result[^1].Start };
                result.RemoveAt(result.Count - 1);
            }
        }
        return result;
    }

    private static bool CanMerge(CellGridPiece a, CellGridPiece b)
    {
        var span = b.End.OffsetFrom(a.Start);
        var length = span.Length;
        return length > Epsilon && a.End.OffsetFrom(a.Start).Dot(b.End.OffsetFrom(b.Start)) > 0 &&
            Math.Abs(span.Cross(b.Start.OffsetFrom(a.Start))) / length <= Epsilon;
    }

    private static double Project(Vector2d normal, Point2d point) => normal.X * point.X + normal.Y * point.Y;

    private static double AngleAt(Point2d center, Point2d point) => Math.Atan2(point.Y - center.Y, point.X - center.X);
}
