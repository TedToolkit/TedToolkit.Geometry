// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's cell_grid/free.rs.

namespace TedToolkit.Geometry;

internal static class CellGridFreeClip
{
    private const double OnBoundary = 1e-7;
    private const double MinimumArea = 1e-9;
    private readonly record struct Cut(double Fraction, Point2d Point);

    internal static List<CellGridContour>? Intersect(CellGridField field, CellGridConvex convex, Point2d center, double? radius)
    {
        var cell = CellPieces(convex, center, radius);
        var bounds = radius is { } r
            ? new Bounds2d(center.X - r, center.Y - r, center.X + r, center.Y + r)
            : convex.Bounds;
        return Intersect(field, cell, bounds, radius is { } circle ? point => point.DistanceTo(center) < circle : convex.Contains);
    }

    internal static List<CellGridContour>? IntersectRounded(CellGridField field, CellGridConvex core, ReadOnlySpan<ProfileArc> arcs)
    {
        var radius = arcs[0].Radius;
        var pieces = new CellGridPiece[2 * arcs.Length];
        for (var i = 0; i < arcs.Length; i++)
        {
            var arc = arcs[i];
            var start = arc.Start;
            pieces[2 * i] = new(arcs[CellGridSnapGeometry.Previous(i, arcs.Length)].End, start);
            pieces[2 * i + 1] = new(start, arc.End, arc.Radius, arc.Center, arc.StartAngleRadians, arc.SweepRadians);
        }
        return Intersect(field, pieces, CellGridBoundaryIndex.Grow(core.Bounds, radius), Contains);

        bool Contains(Point2d point)
        {
            if (core.Contains(point))
                return true;
            var corners = core.Vertices;
            for (var i = 0; i < corners.Length; i++)
                if (CellGridPiece.ToSegment(point, corners[i], corners[CellGridSnapGeometry.Next(i, corners.Length)]) < radius)
                    return true;
            return false;
        }
    }

    private static List<CellGridContour>? Intersect(CellGridField field, CellGridPiece[] cell, Bounds2d bounds,
        Func<Point2d, bool> contains) =>
        Intersect(cell, field.NearbyPieces(CellGridBoundaryIndex.Grow(bounds, CellGridPiece.BoundaryTolerance)),
            contains, field.Contains, default);

    internal static List<CellGridContour>? Intersect(CellGridField field, CellGridContour cell, CancellationToken token) =>
        Intersect(cell.Pieces, field.NearbyPieces(CellGridBoundaryIndex.Grow(cell.Bounds, CellGridPiece.BoundaryTolerance)),
            cell.Contains, field.Contains, token);

    internal static List<CellGridContour>? Intersect(CellGridContour field, CellGridContour cell, CancellationToken token) =>
        Intersect(cell.Pieces, field.Pieces, cell.Contains, field.Contains, token);

    internal static double BoundaryDistance(CellGridPiece first, CellGridPiece second)
    {
        Span<Point2d> hits = stackalloc Point2d[4];
        return Intersections(first, second, hits) == 0 ? first.DistanceToDisjointPiece(second) : 0;
    }

    private static List<CellGridContour>? Intersect(CellGridPiece[] cell, CellGridPiece[] near,
        Func<Point2d, bool> contains, Func<Point2d, bool> fieldContains, CancellationToken token)
    {
        var nearBoxes = Array.ConvertAll(near, piece => piece.GetBounds());
        var cellCuts = new List<Cut>?[cell.Length];
        var fieldCuts = new List<Cut>?[near.Length];
        Span<Point2d> crossings = stackalloc Point2d[4];
        for (var i = 0; i < cell.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            var cellPiece = cell[i];
            var cellBounds = cellPiece.GetBounds();
            for (var j = 0; j < near.Length; j++)
            {
                if (!CellGridBoundaryIndex.Overlaps(cellBounds, nearBoxes[j], 1e-9))
                    continue;
                var fieldPiece = near[j];
                var count = Intersections(cellPiece, fieldPiece, crossings);
                for (var k = 0; k < count; k++)
                {
                    var point = crossings[k];
                    (cellCuts[i] ??= []).Add(new(cellPiece.GetFraction(point), point));
                    (fieldCuts[j] ??= []).Add(new(fieldPiece.GetFraction(point), point));
                }
            }
        }

        var kept = new List<CellGridPiece>();
        for (var i = 0; i < cell.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            foreach (var piece in Split(cell[i], cellCuts[i]))
            {
                var midpoint = piece.Midpoint;
                CellGridPiece? along = null;
                var nearest = double.PositiveInfinity;
                foreach (var edge in near)
                {
                    var distance = edge.DistanceTo(midpoint);
                    if (distance <= OnBoundary && distance < nearest)
                    {
                        nearest = distance;
                        along = edge;
                    }
                }
                if (along is { } boundary ? piece.DirectionAt(midpoint).Dot(boundary.DirectionAt(midpoint)) > 0 : fieldContains(midpoint))
                    kept.Add(piece);
            }
        }
        for (var i = 0; i < near.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            foreach (var piece in Split(near[i], fieldCuts[i]))
            {
                var midpoint = piece.Midpoint;
                if (cell.Any(boundary => boundary.DistanceTo(midpoint) <= OnBoundary))
                    continue;
                if (contains(midpoint))
                    kept.Add(piece);
            }
        }
        return Chain(kept, token);
    }

    private static CellGridPiece[] CellPieces(CellGridConvex polygon, Point2d center, double? radius)
    {
        if (radius is { } circle)
        {
            var arc = CellGridPiece.Arc(center, circle, 0, Math.Tau);
            return [arc with { End = arc.Start }];
        }
        var vertices = polygon.Vertices;
        var pieces = new CellGridPiece[vertices.Length];
        for (var i = 0; i < pieces.Length; i++)
            pieces[i] = new(vertices[i], vertices[(i + 1) % pieces.Length]);
        return pieces;
    }

    internal static int Intersections(CellGridPiece a, CellGridPiece b, Span<Point2d> hits)
    {
        if (!a.IsArc && !b.IsArc)
            return LineIntersections(a, b, hits);
        if (a.IsArc && b.IsArc)
            return ArcIntersections(a, b, hits);
        var arc = a.IsArc ? a : b;
        var line = a.IsArc ? b : a;
        var count = CellGridPiece.CircleSegment(arc.Center, arc.Radius, line.Start, line.End, hits);
        var written = 0;
        for (var i = 0; i < count; i++)
            if (OnArc(arc, hits[i]))
                hits[written++] = hits[i];
        return written;
    }

    private static int LineIntersections(CellGridPiece a, CellGridPiece b, Span<Point2d> hits)
    {
        var d = a.End.OffsetFrom(a.Start);
        var e = b.End.OffsetFrom(b.Start);
        var scale = d.Length * e.Length;
        if (!(scale > 0))
            return 0;
        var den = d.Cross(e);
        var from = b.Start.OffsetFrom(a.Start);
        if (Math.Abs(den) > 1e-12 * scale)
        {
            var t = from.Cross(e) / den;
            var u = from.Cross(d) / den;
            if (t is >= -1e-9 and <= 1 + 1e-9 && u is >= -1e-9 and <= 1 + 1e-9)
            {
                hits[0] = a.Start.Along(d, Math.Clamp(t, 0, 1));
                return 1;
            }
            return 0;
        }
        if (Math.Abs(from.Cross(d)) > 1e-9 * d.Length)
            return 0;
        var count = 0;
        if (a.GetFraction(b.Start) is >= 0 and <= 1)
            hits[count++] = b.Start;
        if (a.GetFraction(b.End) is >= 0 and <= 1)
            hits[count++] = b.End;
        if (b.GetFraction(a.Start) is >= 0 and <= 1)
            hits[count++] = a.Start;
        if (b.GetFraction(a.End) is >= 0 and <= 1)
            hits[count++] = a.End;
        return count;
    }

    private static int ArcIntersections(CellGridPiece a, CellGridPiece b, Span<Point2d> hits)
    {
        var offset = b.Center.OffsetFrom(a.Center);
        var distance = offset.Length;
        var count = 0;
        if (distance < 1e-12)
        {
            if (Math.Abs(a.Radius - b.Radius) >= 1e-9)
                return 0;
            if (OnArc(a, b.Start))
                hits[count++] = b.Start;
            if (OnArc(a, b.End))
                hits[count++] = b.End;
            if (OnArc(b, a.Start))
                hits[count++] = a.Start;
            if (OnArc(b, a.End))
                hits[count++] = a.End;
            return count;
        }
        if (distance > a.Radius + b.Radius + 1e-9 || distance < Math.Abs(a.Radius - b.Radius) - 1e-9)
            return 0;
        var unit = new Vector2d(offset.X / distance, offset.Y / distance);
        var along = (a.Radius * a.Radius - b.Radius * b.Radius + distance * distance) / (2 * distance);
        var height = Math.Sqrt(Math.Max(0, a.Radius * a.Radius - along * along));
        var foot = a.Center.Along(unit, along);
        var perpendicular = new Vector2d(-unit.Y, unit.X);
        var first = foot.Along(perpendicular, height);
        var second = foot.Along(perpendicular, -height);
        if (OnArc(a, first) && OnArc(b, first))
            hits[count++] = first;
        if (OnArc(a, second) && OnArc(b, second) && (count == 0 || first.DistanceTo(second) >= 1e-9))
            hits[count++] = second;
        return count;
    }

    private static bool OnArc(CellGridPiece arc, Point2d point)
    {
        var d = point.OffsetFrom(arc.Center);
        return arc.IncludesAngle(Math.Atan2(d.Y, d.X), 1e-9);
    }

    private static IEnumerable<CellGridPiece> Split(CellGridPiece piece, List<Cut>? cuts)
    {
        var length = piece.Length;
        var first = new Cut(0, piece.Start);
        if (cuts is not null)
        {
            foreach (var cut in cuts.OrderBy(cut => cut.Fraction))
            {
                if ((cut.Fraction - first.Fraction) * length <= OnBoundary || (1 - cut.Fraction) * length <= OnBoundary)
                    continue;
                if (Subpiece(piece, first, cut) is { } part)
                    yield return part;
                first = cut;
            }
        }
        if (Subpiece(piece, first, new(1, piece.End)) is { } last)
            yield return last;
    }

    private static CellGridPiece? Subpiece(CellGridPiece piece, Cut first, Cut last)
    {
        if (!piece.IsArc)
            return first.Point.DistanceTo(last.Point) > 1e-9 ? new CellGridPiece(first.Point, last.Point) : null;
        var sweep = (last.Fraction - first.Fraction) * piece.Sweep;
        return Math.Abs(sweep) > 1e-9 ? new CellGridPiece(first.Point, last.Point, piece.Radius, piece.Center,
            piece.StartAngle + first.Fraction * piece.Sweep, sweep) : null;
    }

    private static List<CellGridContour>? Chain(List<CellGridPiece> segments, CancellationToken token)
    {
        var used = new bool[segments.Count];
        var loops = new List<CellGridContour>();
        for (var i = 0; i < used.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            if (used[i])
                continue;
            var first = segments[i];
            var pieces = new List<CellGridPiece> { first };
            used[i] = true;
            var end = first.End;
            while (end.DistanceTo(first.Start) > CellGridPiece.BoundaryTolerance)
            {
                token.ThrowIfCancellationRequested();
                var nearest = double.PositiveInfinity;
                var next = -1;
                for (var j = 0; j < used.Length; j++)
                {
                    if (used[j])
                        continue;
                    var distance = segments[j].Start.DistanceTo(end);
                    if (distance <= CellGridPiece.BoundaryTolerance && distance < nearest)
                        (next, nearest) = (j, distance);
                }
                if (next < 0)
                    return null;
                used[next] = true;
                pieces.Add(segments[next]);
                end = segments[next].End;
            }
            var loop = new CellGridContour(pieces.ToArray());
            if (Math.Abs(loop.Area) > MinimumArea)
                loops.Add(loop);
        }
        return loops;
    }
}
