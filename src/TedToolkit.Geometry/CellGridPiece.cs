// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's cell_grid/region.rs and the line and arc distances in cell_grid/exact.rs.

namespace TedToolkit.Geometry;

internal readonly record struct CellGridPiece(Point2d Start, Point2d End,
    double Radius = 0, Point2d Center = default, double StartAngle = 0, double Sweep = 0, bool IsLatticeLine = false)
{
    internal const double BoundaryTolerance = 1e-6;
    private const double RoundingEpsilon = 2.220446049250313e-16;

    internal bool IsArc => Radius > 0;
    internal double Length => IsArc ? Radius * Math.Abs(Sweep) : Start.DistanceTo(End);
    internal Point2d Midpoint => IsArc ? ArcPoint(Center, Radius, StartAngle + .5 * Sweep) :
        new((Start.X + End.X) * .5, (Start.Y + End.Y) * .5);

    internal static CellGridPiece Arc(Point2d center, double radius, double start, double sweep) =>
        new(ArcPoint(center, radius, start), ArcPoint(center, radius, start + sweep), radius, center, start, sweep);

    internal CellGridPiece Reverse() => this with { Start = End, End = Start, StartAngle = StartAngle + Sweep, Sweep = -Sweep };

    internal Bounds2d GetBounds()
    {
        var bounds = new Bounds2d(Start, End);
        if (!IsArc)
            return bounds;
        Span<double> cuts = stackalloc double[8];
        var count = InteriorQuarters(cuts, 0);
        for (var i = 0; i < count; i++)
            bounds = bounds.Include(ArcPoint(Center, Radius, cuts[i]));
        return bounds;
    }

    internal double AreaTerm(Point2d origin) => .5 * Start.OffsetFrom(origin).Cross(End.OffsetFrom(origin)) +
        (IsArc ? .5 * Radius * Radius * (Sweep - Math.Sin(Sweep)) : 0);

    internal bool IncludesAngle(double angle, double tolerance)
    {
        var along = PositiveAngle(Sweep >= 0 ? angle - StartAngle : StartAngle - angle);
        return along <= Math.Abs(Sweep) + tolerance || along >= Math.Tau - tolerance;
    }

    internal double GetFraction(Point2d point)
    {
        if (IsArc)
        {
            var relative = point.OffsetFrom(Center);
            var angle = Math.Atan2(relative.Y, relative.X);
            return PositiveAngle(Sweep >= 0 ? angle - StartAngle : StartAngle - angle) / Math.Abs(Sweep);
        }
        var direction = End.OffsetFrom(Start);
        return direction.LengthSquared > 0 ? point.OffsetFrom(Start).Dot(direction) / direction.LengthSquared : 0;
    }

    internal Vector2d DirectionAt(Point2d at)
    {
        var direction = End.OffsetFrom(Start);
        if (IsArc)
        {
            var radial = at.OffsetFrom(Center);
            var sign = Sweep > 0 ? 1 : -1;
            direction = new(-radial.Y * sign, radial.X * sign);
        }
        var length = direction.Length;
        return length > 1e-9 && double.IsFinite(length) ? new(direction.X / length, direction.Y / length) : default;
    }

    internal bool RayParity(Point2d p)
    {
        if (!IsArc)
            return (Start.Y > p.Y) != (End.Y > p.Y) &&
                Start.X + (p.Y - Start.Y) * (End.X - Start.X) / (End.Y - Start.Y) > p.X;

        // Use welded endpoint heights and exact heights at the top and bottom.
        Span<double> cuts = stackalloc double[8];
        var count = InteriorQuarters(cuts, Math.PI / 2);
        if (Sweep < 0)
            cuts[..count].Reverse();
        var previous = StartAngle;
        var y = Start.Y;
        var odd = false;
        for (var i = 0; i <= count; i++)
        {
            var next = i == count ? StartAngle + Sweep : cuts[i];
            var sine = Math.Sin(next);
            if (i < count && Math.Abs(sine) <= .5)
                continue;
            var nextY = i == count ? End.Y : Center.Y + (sine > 0 ? Radius : -Radius);
            if ((y > p.Y) != (nextY > p.Y))
            {
                var dy = p.Y - Center.Y;
                var half = Math.Sqrt(Math.Max(0, Radius * Radius - dy * dy));
                var x = Center.X + (Math.Cos(.5 * (previous + next)) > 0 ? half : -half);
                odd ^= x > p.X;
            }
            previous = next;
            y = nextY;
        }
        return odd;
    }

    internal bool Meets(CellGridConvex polygon)
    {
        if (!IsArc)
            return polygon.MeetsSegment(Start, End);
        if (polygon.Contains(Start) || polygon.Contains(End))
            return true;
        Span<Point2d> hits = stackalloc Point2d[2];
        var vertices = polygon.Vertices;
        for (var i = 0; i < vertices.Length; i++)
        {
            var count = CircleSegment(Center, Radius, vertices[i], vertices[(i + 1) % vertices.Length], hits);
            for (var j = 0; j < count; j++)
            {
                var v = hits[j].OffsetFrom(Center);
                if (IncludesAngle(Math.Atan2(v.Y, v.X), 1e-9))
                    return true;
            }
        }
        return false;
    }

    internal double DistanceTo(Point2d point)
    {
        if (!IsArc)
            return ToSegment(point, Start, End);
        var v = point.OffsetFrom(Center);
        return IncludesAngle(Math.Atan2(v.Y, v.X), 0) ? Math.Abs(v.Length - Radius) :
            Math.Min(point.DistanceTo(Start), point.DistanceTo(End));
    }

    internal double DistanceToSegment(Point2d a, Point2d b)
    {
        if (!IsArc)
            return SegmentDistance(a, b, Start, End);
        if (b.OffsetFrom(Center).LengthSquared < a.OffsetFrom(Center).LengthSquared)
            (a, b) = (b, a);
        var f = a.OffsetFrom(Center);
        var d = b.OffsetFrom(a);
        var length = d.Length;
        var distance = Math.Min(Math.Min(DistanceTo(a), DistanceTo(b)),
            Math.Min(ToSegment(Start, a, b), ToSegment(End, a, b)));
        if (length <= 0)
            return distance;
        var u = new Vector2d(d.X / length, d.Y / length);
        var side = u.Cross(f);
        var h = Math.Abs(side);
        var along = -f.Dot(u);
        var foot = new Vector2d(-u.Y * side, u.X * side);
        var tol = 16 * RoundingEpsilon * (f.Length + length);
        if (h <= Radius + 4 * RoundingEpsilon * f.Length)
        {
            var half = h < Radius ? Math.Sqrt((Radius - h) * (Radius + h)) : 0;
            foreach (var step in (ReadOnlySpan<double>)[-half, half])
            {
                var position = along + step;
                if (position >= -tol && position <= length + tol)
                {
                    var q = new Vector2d(foot.X + u.X * (position - along), foot.Y + u.Y * (position - along));
                    if (IncludesAngle(Math.Atan2(q.Y, q.X), 0))
                        return 0;
                }
            }
        }
        if (h > 1e-300 && along > 0 && along < length && IncludesAngle(Math.Atan2(foot.Y, foot.X), 0))
            distance = Math.Min(distance, Math.Abs(h - Radius));
        return distance;
    }

    internal double DistanceToDisjointPiece(CellGridPiece other)
    {
        if (!other.IsArc)
            return DistanceToSegment(other.Start, other.End);
        if (!IsArc)
            return other.DistanceToSegment(Start, End);

        var distance = Math.Min(Math.Min(DistanceTo(other.Start), DistanceTo(other.End)),
            Math.Min(other.DistanceTo(Start), other.DistanceTo(End)));
        var centers = other.Center.OffsetFrom(Center);
        var length = centers.Length;
        if (length == 0)
            return distance;

        // Apart from endpoints, the closest points of disjoint circular arcs lie on the line of centers.
        var axis = new Vector2d(centers.X / length, centers.Y / length);
        foreach (var side in (ReadOnlySpan<double>)[-1, 1])
        {
            if (!IncludesAngle(Math.Atan2(side * axis.Y, side * axis.X), 0))
                continue;
            var point = Center.Along(axis, side * Radius);
            foreach (var otherSide in (ReadOnlySpan<double>)[-1, 1])
                if (other.IncludesAngle(Math.Atan2(otherSide * axis.Y, otherSide * axis.X), 0))
                    distance = Math.Min(distance, point.DistanceTo(other.Center.Along(axis, otherSide * other.Radius)));
        }
        return distance;
    }

    internal static double ToSegment(Point2d point, Point2d first, Point2d last)
    {
        if (last.OffsetFrom(point).LengthSquared < first.OffsetFrom(point).LengthSquared)
            (first, last) = (last, first);
        var f = first.OffsetFrom(point);
        var d = last.OffsetFrom(first);
        var length2 = d.LengthSquared;
        if (!(length2 > 0))
            return f.Length;
        var t = -f.Dot(d) / length2;
        if (t <= 0)
            return f.Length;
        if (t >= 1)
            return new Vector2d(f.X + d.X, f.Y + d.Y).Length;
        return Math.Abs(f.Cross(d)) / Math.Sqrt(length2);
    }

    private static double SegmentDistance(Point2d a, Point2d b, Point2d c, Point2d d)
    {
        var ab = b.OffsetFrom(a);
        var cd = d.OffsetFrom(c);
        if (Opposite(ab.Cross(c.OffsetFrom(a)), ab.Cross(d.OffsetFrom(a))) &&
            Opposite(cd.Cross(a.OffsetFrom(c)), cd.Cross(b.OffsetFrom(c))))
            return 0;
        return Math.Min(Math.Min(ToSegment(a, c, d), ToSegment(b, c, d)), Math.Min(ToSegment(c, a, b), ToSegment(d, a, b)));

        static bool Opposite(double x, double y) => x < 0 && y > 0 || x > 0 && y < 0;
    }

    internal static int CircleSegment(Point2d center, double radius, Point2d a, Point2d b, Span<Point2d> hits)
    {
        var d = b.OffsetFrom(a);
        var length = d.Length;
        if (!(length > 1e-9))
            return 0;
        var unit = new Vector2d(d.X / length, d.Y / length);
        var normal = new Vector2d(-unit.Y, unit.X);
        var off = normal.Dot(a.OffsetFrom(center));
        var rim = radius - Math.Abs(off);
        if (rim < 0)
            return 0;
        var half = Math.Sqrt(rim * (radius + Math.Abs(off)));
        var foot = center.Along(normal, off);
        var count = 0;
        foreach (var along in (ReadOnlySpan<double>)[-half, half])
        {
            var point = foot.Along(unit, along);
            var place = point.OffsetFrom(a).Dot(unit);
            var slack = 1e-12 * length;
            if (place >= -slack && place <= length + slack)
                hits[count++] = point;
        }
        return count;
    }

    internal static double PositiveAngle(double angle)
    {
        var mod = angle % Math.Tau;
        return mod < 0 ? mod + Math.Tau : mod;
    }

    private static Point2d ArcPoint(Point2d center, double radius, double angle)
    {
        var (sin, cos) = Math.SinCos(angle);
        return center.Along(new(cos, sin), radius);
    }

    private int InteriorQuarters(Span<double> values, double phase)
    {
        const double step = Math.PI / 2;
        var lo = Math.Min(StartAngle, StartAngle + Sweep);
        var hi = Math.Max(StartAngle, StartAngle + Sweep);
        var first = Math.Ceiling((lo - phase) / step);
        var count = 0;
        for (var i = 0; i < 9; i++)
        {
            var angle = phase + (first + i) * step;
            if (angle >= hi)
                break;
            if (angle > lo && count < values.Length)
                values[count++] = angle;
        }
        return count;
    }
}

internal sealed class CellGridConvex
{
    private readonly (Vector2d Normal, double Offset)[] _halfplanes;
    internal CellGridConvex(Point2d[] vertices)
    {
        Vertices = vertices;
        _halfplanes = new (Vector2d, double)[vertices.Length];
        var box = new Bounds2d(vertices[0]);
        for (var i = 0; i < vertices.Length; i++)
        {
            var a = vertices[i];
            var d = vertices[(i + 1) % vertices.Length].OffsetFrom(a);
            var length = d.Length;
            if (!(length > 0 && double.IsFinite(length)))
                throw new ArithmeticException("A lattice boundary side is unrepresentable.");
            var n = new Vector2d(-d.Y / length, d.X / length);
            _halfplanes[i] = (n, Dot(n, a));
            box = box.Include(a);
        }
        Bounds = box;
    }

    internal Point2d[] Vertices { get; }
    internal Bounds2d Bounds { get; }

    internal bool Contains(Point2d point)
    {
        foreach (var (normal, offset) in _halfplanes)
            if (!(Dot(normal, point) >= offset))
                return false;
        return true;
    }

    internal bool MeetsSegment(Point2d a, Point2d b)
    {
        var start = 0d;
        var end = 1d;
        foreach (var (normal, offset) in _halfplanes)
        {
            var fa = Dot(normal, a) - offset;
            var fb = Dot(normal, b) - offset;
            if (fa < 0 && fb < 0)
                return false;
            if (fa >= 0 && fb >= 0)
                continue;
            var t = fa / (fa - fb);
            if (fa < 0)
                start = Math.Max(start, t);
            else
                end = Math.Min(end, t);
            if (start > end)
                return false;
        }
        return true;
    }

    internal CellGridConvex Shrink(double distance)
    {
        var vertices = new Point2d[Vertices.Length];
        for (var i = 0; i < vertices.Length; i++)
        {
            var (a, d) = _halfplanes[(i + vertices.Length - 1) % vertices.Length];
            var (b, e) = _halfplanes[i];
            var det = a.Cross(b);
            if (Math.Abs(det) < 1e-12)
                return this;
            d += distance;
            e += distance;
            vertices[i] = new((d * b.Y - e * a.Y) / det, (a.X * e - b.X * d) / det);
        }
        return new(vertices);
    }

    private static double Dot(Vector2d direction, Point2d p) => direction.X * p.X + direction.Y * p.Y;
}
