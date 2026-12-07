// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-tess/src/mesher/motorcycle.rs.

namespace TedToolkit.Geometry.Tess;

internal static class FaceChartTraces
{
    private const int MaximumPeaks = 512;

    internal static ChartTrace[] FromBoundary(List<Point2d> boundary, int[][] loops, Vector2d scale, double snap)
    {
        if (boundary.Count == 0 || !(scale.X > 0 && scale.Y > 0) || !double.IsFinite(scale.X) || !double.IsFinite(scale.Y))
            return [];
        var points = boundary.ConvertAll(p => new Point2d(p.X * scale.X, p.Y * scale.Y));
        if (points.Any(p => !p.IsFinite))
            return [];
        var extent = Math.Max(points.Max(p => p.X) - points.Min(p => p.X), points.Max(p => p.Y) - points.Min(p => p.Y));
        if (!(extent > 0 && double.IsFinite(extent)))
            return [];
        var epsilon = extent * 1e-9;
        var segments = new List<(int A, int B)>();
        foreach (var loop in loops)
            for (var i = 0; i < loop.Length; i++)
                segments.Add((loop[i], loop[(i + 1) % loop.Length]));

        var rays = FindPeaks(points, loops, segments, extent, epsilon);
        ReachBoundary(points, segments, rays, epsilon);
        var stops = FindStops(rays, epsilon, snap);
        var output = new List<ChartTrace>();
        var indices = new int[rays.Length];
        Array.Fill(indices, -1);
        var count = 0;
        for (var i = 0; i < stops.Length; i++)
            if (stops[i].HasValue)
                indices[i] = count++;

        for (var i = 0; i < rays.Length; i++)
        {
            if (stops[i] is not { } stop)
                continue;
            var ray = rays[i];
            var start = new Point2d(ray.Origin.X / scale.X, ray.Origin.Y / scale.Y);
            var limit = Read(ray.Origin, ray.AlongU) + ray.Sign * stop.Distance;
            var end = ray.AlongU ? new Point2d(limit / scale.X, start.Y) : new Point2d(start.X, limit / scale.Y);
            var from = Read(start, ray.AlongU);
            var to = Read(end, ray.AlongU);
            var axis = ray.AlongU ? SurfaceParameterAxis.V : SurfaceParameterAxis.U;
            var span = new TrimmedFaceGrid.Trace(axis, Read(start, !ray.AlongU), Math.Min(from, to), Math.Max(from, to));
            var termination = stop.Kind == StopKind.Boundary
                ? new TraceEnd(StopKind.Boundary, ray.Hit.A, ray.Hit.B)
                : new TraceEnd(stop.Kind, indices[stop.Other]);
            output.Add(new(span, ray.Node, start, end, termination));
        }
        return [.. output];
    }

    private static Ray[] FindPeaks(List<Point2d> points, int[][] loops, List<(int A, int B)> segments, double extent, double epsilon)
    {
        var rays = new List<Ray>();
        foreach (var loop in loops)
        {
            if (loop.Length < 3)
                continue;
            for (var i = 0; i < loop.Length; i++)
            {
                var index = loop[i];
                var prev = points[loop[(i + loop.Length - 1) % loop.Length]];
                var origin = points[index];
                var next = points[loop[(i + 1) % loop.Length]];
                Check(alongU: true, prev.X - origin.X, next.X - origin.X);
                Check(alongU: false, prev.Y - origin.Y, next.Y - origin.Y);
                if (rays.Count > MaximumPeaks)
                    return [];

                void Check(bool alongU, double before, double after)
                {
                    if (Math.Abs(before) <= epsilon && Math.Abs(after) <= epsilon)
                        return;
                    var sign = 0;
                    if (before >= -epsilon && after >= -epsilon)
                        sign = -1;
                    else if (before <= epsilon && after <= epsilon)
                        sign = 1;
                    if (sign == 0)
                        return;
                    var probe = sign * extent * 1e-6;
                    var beyond = alongU ? origin with { X = origin.X + probe } : origin with { Y = origin.Y + probe };
                    if (Contains(beyond))
                        rays.Add(new(origin, index, alongU, sign, double.PositiveInfinity, default));
                }
            }
        }
        return [.. rays];

        bool Contains(Point2d q)
        {
            var odd = false;
            foreach (var (from, to) in segments)
            {
                var (a, b) = (points[from], points[to]);
                if ((a.Y > q.Y) != (b.Y > q.Y) && q.X < a.X + (q.Y - a.Y) / (b.Y - a.Y) * (b.X - a.X))
                    odd = !odd;
            }
            return odd;
        }
    }

    private static void ReachBoundary(List<Point2d> points, List<(int A, int B)> segments, Ray[] rays, double epsilon)
    {
        for (var i = 0; i < rays.Length; i++)
        {
            var ray = rays[i];
            var station = Read(ray.Origin, !ray.AlongU);
            var origin = Read(ray.Origin, ray.AlongU);
            var reach = double.PositiveInfinity;
            (int A, int B) hit = default;
            foreach (var (a, b) in segments)
            {
                if (a == ray.Node || b == ray.Node)
                    continue;
                var start = points[a];
                var end = points[b];
                var s = Read(start, !ray.AlongU);
                var t = Read(end, !ray.AlongU);
                if (station < Math.Min(s, t) || station > Math.Max(s, t))
                    continue;
                var first = Read(start, ray.AlongU);
                var last = Read(end, ray.AlongU);
                double distance;
                if (Math.Abs(t - s) <= epsilon)
                {
                    var near = (first - origin) * ray.Sign;
                    var far = (last - origin) * ray.Sign;
                    distance = Math.Min(near > epsilon ? near : double.PositiveInfinity, far > epsilon ? far : double.PositiveInfinity);
                }
                else
                    distance = ((first + (station - s) / (t - s) * (last - first)) - origin) * ray.Sign;
                if (distance > epsilon && distance < reach)
                    (reach, hit) = (distance, (a, b));
            }
            rays[i] = ray with { Reach = reach, Hit = hit };
        }
    }

    private static Arrival?[] FindStops(Ray[] rays, double epsilon, double snap)
    {
        var sameLine = snap > epsilon ? snap : epsilon;
        var events = new List<Arrival>();
        for (var i = 0; i < rays.Length; i++)
        {
            var a = rays[i];
            if (double.IsFinite(a.Reach))
                events.Add(new(i, a.Reach, StopKind.Boundary));
            for (var j = i + 1; j < rays.Length; j++)
            {
                var b = rays[j];
                var first = (Read(b.Origin, a.AlongU) - Read(a.Origin, a.AlongU)) * a.Sign;
                if (a.AlongU != b.AlongU)
                {
                    var second = (Read(a.Origin, b.AlongU) - Read(b.Origin, b.AlongU)) * b.Sign;
                    if (!(first > epsilon && first < a.Reach && second > epsilon && second < b.Reach))
                        continue;
                    if (first >= second)
                        events.Add(new(i, first, StopKind.Trace, j, second));
                    if (second >= first)
                        events.Add(new(j, second, StopKind.Trace, i, first));
                }
                else if (a.Sign != b.Sign && first > epsilon &&
                    Math.Abs(Read(a.Origin, !a.AlongU) - Read(b.Origin, !b.AlongU)) <= sameLine)
                {
                    var half = .5 * first;
                    if (half < a.Reach && half < b.Reach)
                        events.Add(new(i, half, StopKind.HeadOn, j));
                }
            }
        }

        var stops = new Arrival?[rays.Length];
        // Stable ordering keeps equal-time events in boundary order.
        foreach (var arrival in events.OrderBy(e => e.Distance))
        {
            if (stops[arrival.Who].HasValue)
                continue;
            if (arrival.Kind == StopKind.Trace && stops[arrival.Other] is { } earlier && earlier.Distance < arrival.EarlierDistance)
                continue;
            if (arrival.Kind == StopKind.HeadOn)
            {
                if (stops[arrival.Other].HasValue)
                    continue;
                stops[arrival.Other] = arrival with { Who = arrival.Other, Other = arrival.Who };
            }
            stops[arrival.Who] = arrival;
        }
        return stops;
    }

    private static double Read(Point2d point, bool alongU) => alongU ? point.X : point.Y;

    internal enum StopKind { Boundary, Trace, HeadOn }
    internal readonly record struct TraceEnd(StopKind Kind, int FirstIndex, int SecondIndex = -1);
    internal readonly record struct ChartTrace(TrimmedFaceGrid.Trace Span, int Source, Point2d Start, Point2d End, TraceEnd Termination);
    private readonly record struct Ray(Point2d Origin, int Node, bool AlongU, int Sign, double Reach, (int A, int B) Hit);
    private readonly record struct Arrival(int Who, double Distance, StopKind Kind, int Other = -1, double EarlierDistance = 0);
}
