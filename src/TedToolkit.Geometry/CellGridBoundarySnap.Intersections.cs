// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the snapped-loop simplicity and overlap tests in SolidCore's cell_grid/snap.rs.

namespace TedToolkit.Geometry;

internal static partial class CellGridBoundarySnap
{
    private static bool IsSimple(CellGridPiece[] pieces, CancellationToken cancellationToken)
    {
        Span<Point2d> points = stackalloc Point2d[4];
        for (var i = 0; i < pieces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var a = pieces[i];
            for (var j = i + 1; j < pieces.Length; j++)
            {
                var b = pieces[j];
                if (Overlaps(a, b))
                    return false;
                var count = Intersections(a, b, points);
                var adjacent = j == i + 1 || i == 0 && j == pieces.Length - 1;
                for (var k = 0; k < count; k++)
                {
                    var p = points[k];
                    if (!adjacent ||
                        !(a.End.DistanceTo(b.Start) <= Epsilon && a.End.DistanceTo(p) <= Epsilon ||
                          b.End.DistanceTo(a.Start) <= Epsilon && b.End.DistanceTo(p) <= Epsilon))
                        return false;
                }
            }
        }
        return true;
    }

    private static bool Overlaps(CellGridPiece a, CellGridPiece b)
    {
        if (a.IsArc != b.IsArc)
            return false;
        if (!a.IsArc)
        {
            var u = a.DirectionAt(a.Start);
            if (u == default)
                return false;
            var c = b.Start.OffsetFrom(a.Start);
            var d = b.End.OffsetFrom(a.Start);
            if (Math.Abs(u.Cross(c)) > Epsilon || Math.Abs(u.Cross(d)) > Epsilon)
                return false;
            var sc = c.Dot(u);
            var sd = d.Dot(u);
            return Math.Min(Math.Max(sc, sd), a.Length) - Math.Max(Math.Min(sc, sd), 0) > Epsilon;
        }
        if (a.Center.DistanceTo(b.Center) > Epsilon || Math.Abs(a.Radius - b.Radius) > Epsilon)
            return false;
        var first = a.Sweep >= 0 ? a.StartAngle : a.StartAngle + a.Sweep;
        var second = b.Sweep >= 0 ? b.StartAngle : b.StartAngle + b.Sweep;
        var shift = CellGridPiece.PositiveAngle(second - first);
        var firstLength = Math.Abs(a.Sweep);
        var reached = shift + Math.Abs(b.Sweep);
        var shared = Math.Max(0, Math.Min(firstLength, reached) - shift) +
            Math.Max(0, Math.Min(firstLength, reached - Math.Tau));
        return shared * a.Radius > Epsilon;
    }

    private static int Intersections(CellGridPiece a, CellGridPiece b, Span<Point2d> hits)
    {
        if (!a.IsArc && !b.IsArc)
            return LineHits(a, b, hits);
        if (a.IsArc && b.IsArc)
            return ArcHits(a, b, hits);
        var arc = a.IsArc ? a : b;
        var line = a.IsArc ? b : a;
        var count = CellGridPiece.CircleSegment(arc.Center, arc.Radius, line.Start, line.End, hits);
        var kept = 0;
        for (var i = 0; i < count; i++)
            if (OnArc(arc, hits[i]))
                hits[kept++] = hits[i];
        return kept;
    }

    private static int LineHits(CellGridPiece a, CellGridPiece b, Span<Point2d> hits)
    {
        var r = a.End.OffsetFrom(a.Start);
        var s = b.End.OffsetFrom(b.Start);
        var det = r.Cross(s);
        var delta = b.Start.OffsetFrom(a.Start);
        if (Math.Abs(det) > 1e-12 * Math.Max(r.Length * s.Length, 1))
        {
            var t = delta.Cross(s) / det;
            var u = delta.Cross(r) / det;
            if (!Within(t) || !Within(u))
                return 0;
            hits[0] = a.Start.Along(r, t);
            return 1;
        }
        if (Math.Abs(delta.Cross(r)) > Epsilon * r.Length)
            return 0;
        var count = 0;
        if (On(a.Start, b.Start, s))
            hits[count++] = a.Start;
        if (On(a.End, b.Start, s))
            hits[count++] = a.End;
        if (On(b.Start, a.Start, r))
            hits[count++] = b.Start;
        if (On(b.End, a.Start, r))
            hits[count++] = b.End;
        return count;

        static bool Within(double t) => t is >= -1e-12 and <= 1 + 1e-12;
        static bool On(Point2d point, Point2d start, Vector2d direction) =>
            Within(point.OffsetFrom(start).Dot(direction) / Math.Max(direction.LengthSquared, 1e-300));
    }

    private static int ArcHits(CellGridPiece a, CellGridPiece b, Span<Point2d> hits)
    {
        var delta = b.Center.OffsetFrom(a.Center);
        var distance = delta.Length;
        var count = 0;
        if (distance <= Epsilon)
        {
            if (Math.Abs(a.Radius - b.Radius) <= Epsilon)
            {
                if (OnArc(b, a.Start))
                    hits[count++] = a.Start;
                if (OnArc(b, a.End))
                    hits[count++] = a.End;
                if (OnArc(a, b.Start))
                    hits[count++] = b.Start;
                if (OnArc(a, b.End))
                    hits[count++] = b.End;
            }
            return count;
        }
        if (distance > a.Radius + b.Radius + Epsilon || distance < Math.Abs(a.Radius - b.Radius) - Epsilon)
            return 0;
        var along = (distance * distance + a.Radius * a.Radius - b.Radius * b.Radius) / (2 * distance);
        var off = Math.Sqrt(Math.Max(0, a.Radius * a.Radius - along * along));
        var unit = new Vector2d(delta.X / distance, delta.Y / distance);
        var perpendicular = new Vector2d(-delta.Y / distance, delta.X / distance);
        var midpoint = a.Center.Along(unit, along);
        var p = midpoint.Along(perpendicular, off);
        var q = midpoint.Along(perpendicular, -off);
        if (OnArc(a, p) && OnArc(b, p))
            hits[count++] = p;
        if (OnArc(a, q) && OnArc(b, q))
            hits[count++] = q;
        return count;
    }

    private static bool OnArc(CellGridPiece arc, Point2d point)
    {
        var offset = point.OffsetFrom(arc.Center);
        return offset.Length > Epsilon && arc.IncludesAngle(Math.Atan2(offset.Y, offset.X), Epsilon / Math.Max(arc.Radius, Epsilon));
    }
}
