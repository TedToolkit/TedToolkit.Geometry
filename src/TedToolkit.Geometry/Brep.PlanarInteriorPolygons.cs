// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the scanline and line clipping helpers in query/planar_disjoint.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private const int MaximumPolygonEvents = 16_384;
    private const int MaximumPolygonPairs = 65_536;

    private static bool? PolygonInteriorsOverlap(PolygonSegment[] a, PolygonSegment[] b, double epsilon,
        CancellationToken cancellationToken)
    {
        if ((long)a.Length * b.Length > MaximumPolygonPairs || a.Length + b.Length > MaximumPolygonEvents)
            return null;
        var rows = a.Concat(b).Select(edge => edge.Start.Y).ToList();
        var i = 0;
        foreach (var first in a)
        {
            var da = Subtract(first.End, first.Start);
            foreach (var second in b)
            {
                if ((++i & 255) == 0)
                    cancellationToken.ThrowIfCancellationRequested();
                var db = Subtract(second.End, second.Start);
                var denominator = da.Cross(db);
                if (Math.Abs(denominator) <= 1e-18)
                    continue;
                var delta = Subtract(second.Start, first.Start);
                var s = delta.Cross(db) / denominator;
                var t = delta.Cross(da) / denominator;
                if (!(0 <= s && s <= 1 && 0 <= t && t <= 1))
                    continue;
                var y = double.Lerp(first.Start.Y, first.End.Y, s);
                if (!double.IsFinite(y) || rows.Count >= MaximumPolygonEvents)
                    return null;
                rows.Add(y);
            }
        }

        SortUnique(rows, epsilon);
        for (i = 1; i < rows.Count; i++)
        {
            if ((i & 255) == 0)
                cancellationToken.ThrowIfCancellationRequested();
            if (rows[i] - rows[i - 1] <= epsilon)
                continue;
            var y = rows[i - 1] / 2 + rows[i] / 2;
            var aa = ScanPolygonRow(a, y);
            var bb = ScanPolygonRow(b, y);
            if (aa is null || bb is null)
                return null;
            var x = 0;
            var z = 0;
            while (x < aa.Count && z < bb.Count)
            {
                var right = Math.Min(aa[x + 1], bb[z + 1]);
                if (right - Math.Max(aa[x], bb[z]) > epsilon)
                    return true;
                if (aa[x + 1] <= bb[z + 1])
                    x += 2;
                else
                    z += 2;
            }
        }
        return false;
    }

    private static Point3d? FindPolygonInteriorPoint(InteriorPolygon face, double epsilon, CancellationToken cancellationToken)
    {
        if (face.Segments.Length + 2 * face.Omissions.Length > MaximumPolygonEvents)
            return null;
        var events = face.Segments.Select(segment => segment.Start.Y).ToList();
        foreach (var box in face.Omissions)
        {
            var corners = box.GetCorners().Select(corner => face.Project(corner).Y).ToArray();
            events.Add(corners.Min());
            events.Add(corners.Max());
        }
        SortUnique(events, epsilon);
        Point3d? witness = null;
        var best = epsilon;
        for (var i = 1; i < events.Count; i++)
        {
            if ((i & 255) == 0)
                cancellationToken.ThrowIfCancellationRequested();
            if (events[i] - events[i - 1] <= 2 * epsilon)
                continue;
            var y = events[i] / 2 + events[i - 1] / 2;
            if (ScanPolygonRow(face.Segments, y) is not { } crossings)
                return null;
            for (var j = 0; j < crossings.Count; j += 2)
            {
                if (crossings[j + 1] - crossings[j] <= 2 * epsilon)
                    continue;
                var uv = new Vector2d(crossings[j] / 2 + crossings[j + 1] / 2, y);
                var lifted = face.Lift(uv);
                if (face.Omissions.Any(box => box.Contains(lifted)))
                    continue;
                var distance = PolygonClearance(face.Segments, uv);
                if (distance > best && PolygonContains(face.Segments, uv, epsilon) == InteriorPoint.Inside)
                {
                    best = distance;
                    witness = lifted;
                }
            }
        }
        return witness;
    }

    private static List<InteriorLineSpan>? ClipPolygonLine(InteriorPolygon face, Point3d origin, Vector3d direction, double epsilon)
    {
        var start = face.Project(origin);
        if (!new Vector2d(direction.Dot(face.U), direction.Dot(face.V)).TryUnitize(out var unit))
            return null;
        var across = new Vector2d(-unit.Y, unit.X);
        var stations = new List<double>();
        foreach (var edge in face.Segments)
        {
            var a = Subtract(edge.Start, start);
            var b = Subtract(edge.End, start);
            var da = a.Dot(across);
            var db = b.Dot(across);
            if (Math.Abs(da) <= epsilon && Math.Abs(db) <= epsilon)
            {
                stations.Add(a.Dot(unit));
                stations.Add(b.Dot(unit));
            }
            else if (Math.Abs(da - db) > 1e-18 && (da <= epsilon && db >= -epsilon || da >= -epsilon && db <= epsilon))
                stations.Add(double.Lerp(a.Dot(unit), b.Dot(unit), Math.Clamp(da / (da - db), 0, 1)));
        }
        SortUnique(stations, epsilon);
        var result = new List<InteriorLineSpan>();
        for (var i = 1; i < stations.Count; i++)
        {
            var a = stations[i - 1];
            var b = stations[i];
            if (b - a <= epsilon)
                continue;
            var mid = Offset(start, unit, a / 2 + b / 2);
            switch (PolygonContains(face.Segments, mid, epsilon))
            {
                case InteriorPoint.Inside:
                    result.Add(new(a, b, null, default));
                    break;
                case InteriorPoint.Boundary:
                    if (ReadBoundarySpan(mid, a, b) is not { } span)
                        return null;
                    result.Add(span);
                    break;
            }
        }
        return result;

        InteriorLineSpan? ReadBoundarySpan(Vector2d mid, double a, double b)
        {
            BrepEdgeId? contact = null;
            var closest = double.PositiveInfinity;
            foreach (var edge in face.Edges)
            {
                var distance = InteriorSegmentDistance(mid, edge.UvStart, edge.UvEnd);
                if (distance <= epsilon && Math.Abs(Subtract(edge.UvStart, start).Dot(across)) <= epsilon &&
                    Math.Abs(Subtract(edge.UvEnd, start).Dot(across)) <= epsilon)
                {
                    if (edge.Synthetic || contact.HasValue)
                        return null;
                    contact = edge.Edge;
                }
                else
                    closest = Math.Min(closest, distance);
            }
            var step = Math.Min(closest, b - a) / 4;
            if (!contact.HasValue || !(step > 2 * epsilon && double.IsFinite(step)))
                return null;
            var plus = PolygonContains(face.Segments, Offset(mid, across, step), epsilon);
            var minus = PolygonContains(face.Segments, Offset(mid, across, -step), epsilon);
            var sign = (plus, minus) switch
            {
                (InteriorPoint.Inside, InteriorPoint.Outside) => 1,
                (InteriorPoint.Outside, InteriorPoint.Inside) => -1,
                _ => 0,
            };
            return sign == 0 ? null : new(a, b, contact, face.U.Scale(sign * across.X).Add(face.V.Scale(sign * across.Y)));
        }
    }

    private static InteriorPoint PolygonContains(PolygonSegment[] segments, Vector2d point, double epsilon)
    {
        var inside = false;
        foreach (var edge in segments)
        {
            if (InteriorSegmentDistance(point, edge.Start, edge.End) <= epsilon)
                return InteriorPoint.Boundary;
            if ((edge.Start.Y > point.Y) != (edge.End.Y > point.Y) && RowIntersection(edge, point.Y) > point.X)
                inside = !inside;
        }
        return inside ? InteriorPoint.Inside : InteriorPoint.Outside;
    }

    private static List<double>? ScanPolygonRow(PolygonSegment[] segments, double y)
    {
        var xs = new List<double>();
        foreach (var edge in segments)
            if ((edge.Start.Y > y) != (edge.End.Y > y))
            {
                var x = RowIntersection(edge, y);
                if (!double.IsFinite(x))
                    return null;
                xs.Add(x);
            }
        if ((xs.Count & 1) != 0)
            return null;
        xs.Sort();
        return xs;
    }

    private static double RowIntersection(PolygonSegment edge, double y) =>
        double.Lerp(edge.Start.X, edge.End.X, (y - edge.Start.Y) / (edge.End.Y - edge.Start.Y));

    private static double PolygonClearance(PolygonSegment[] segments, Vector2d point) =>
        segments.Min(edge => InteriorSegmentDistance(point, edge.Start, edge.End));

    private static double InteriorSegmentDistance(Vector2d point, Vector2d a, Vector2d b)
    {
        var direction = Subtract(b, a);
        var length = direction.LengthSquared;
        var at = length > 0 ? Math.Clamp(Subtract(point, a).Dot(direction) / length, 0, 1) : 0;
        return Subtract(point, Offset(a, direction, at)).Length;
    }

    private static Vector2d Subtract(Vector2d a, Vector2d b) => new(a.X - b.X, a.Y - b.Y);

    private static Vector2d Offset(Vector2d a, Vector2d d, double at) => new(a.X + d.X * at, a.Y + d.Y * at);

    private static void SortUnique(List<double> values, double epsilon)
    {
        values.Sort();
        var count = 0;
        foreach (var value in System.Runtime.InteropServices.CollectionsMarshal.AsSpan(values))
            if (count == 0 || value - values[count - 1] > epsilon)
                values[count++] = value;
        if (count < values.Count)
            values.RemoveRange(count, values.Count - count);
    }

    private readonly record struct PolygonSegment(Vector2d Start, Vector2d End);
    private readonly record struct InteriorLineSpan(double From, double To, BrepEdgeId? Edge, Vector3d Inward);
}
