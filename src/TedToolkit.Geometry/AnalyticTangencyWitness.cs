// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the carrier intersections in solidcore/src/intersect/curve_class/witness.rs.

namespace TedToolkit.Geometry;

internal enum AnalyticCarrierMeeting
{
    Unresolved,
    Coincident,
    Points,
}

internal readonly record struct AnalyticCarrierContacts(AnalyticCarrierMeeting Kind, ReadOnlyMemory<Point3d> Points = default);

internal readonly struct TangencyCarrier
{
    private TangencyCarrier(Line3d line) => Line = line;
    private TangencyCarrier(Circle3d circle) => Circle = circle;

    internal Line3d? Line { get; }
    internal Circle3d? Circle { get; }

    internal static TangencyCarrier? Read(ICurve3d curve) => curve switch
    {
        Line3d line => NormalizeLine(line.Origin, line.Direction),
        LineSegment3d line => NormalizeLine(line.Start, line.End.OffsetFrom(line.Start)),
        BSplineCurve { Degree: 1 } spline when spline.ControlPoints.Length == 2 =>
            NormalizeLine(spline.ControlPoints[0], spline.ControlPoints[1].OffsetFrom(spline.ControlPoints[0])),
        Circle3d circle when IsRegular(circle) => new(circle),
        CircularArc3d arc when IsRegular(arc.Circle) => new(arc.Circle),
        _ => null,
    };

    private static TangencyCarrier? NormalizeLine(Point3d point, Vector3d vector) =>
        point.IsFinite && vector.TryGetLengthAndDirection(out var length, out var unit) && length > Line3d.EffectiveZero
            ? new(new Line3d(point, unit)) : null;

    private static bool IsRegular(Circle3d circle) =>
        circle.Radius > Line3d.EffectiveZero && circle.Center.IsFinite && circle.Frame.CheckAxes() == FrameAxisIssues.None;
}

internal static class AnalyticTangencyWitness
{
    internal static AnalyticCarrierContacts FindContacts(TangencyCarrier edge, TangencyCarrier other,
        Point3d stretchStart, Point3d stretchEnd, double tolerance, double sineTolerance)
    {
        if (edge.Line is { } first)
        {
            if (other.Line is { } second)
                return FindLineContacts(first, second, stretchStart, stretchEnd, tolerance, sineTolerance);
            if (other.Circle is { } circle)
                return FindLineCircleContacts(first, circle, edgeIsLine: true, tolerance, sineTolerance);
        }
        else if (edge.Circle is { } circle)
        {
            if (other.Line is { } line)
                return FindLineCircleContacts(line, circle, edgeIsLine: false, tolerance, sineTolerance);
            if (other.Circle is { } otherCircle)
                return FindCircleContacts(circle, otherCircle, tolerance, sineTolerance);
        }
        return default;
    }

    internal static bool IsOnStretch(TangencyCarrier edge, Point3d start, Point3d middle, Point3d end, Point3d point, double tolerance)
    {
        if (edge.Line is { } line)
        {
            var a = start.OffsetFrom(line.Origin).Dot(line.Direction);
            var b = end.OffsetFrom(line.Origin).Dot(line.Direction);
            var value = point.OffsetFrom(line.Origin).Dot(line.Direction);
            return value >= Math.Min(a, b) - tolerance && value <= Math.Max(a, b) + tolerance;
        }
        if (edge.Circle is not { } circle)
            return false;
        var first = Angle(start);
        var last = Angle(end);
        var sweep = Wrap(last - first);
        if (Wrap(Angle(middle) - first) > sweep)
            (first, sweep) = (last, Math.Tau - sweep);
        var offset = Wrap(Angle(point) - first);
        var slack = tolerance / circle.Radius;
        return offset <= sweep + slack || offset >= Math.Tau - slack;

        double Angle(Point3d position)
        {
            var arm = position.OffsetFrom(circle.Center);
            return Math.Atan2(arm.Dot(circle.Frame.YAxis), arm.Dot(circle.Frame.XAxis));
        }
    }

    internal static Point3d[]? FindStretchContacts(TangencyCarrier edge, ReadOnlySpan<TangencyCarrier> other,
        Point3d start, Point3d middle, Point3d end, double tolerance, double sineTolerance)
    {
        var chord = end.OffsetFrom(start).Length;
        var points = new List<Point3d>();
        foreach (var carrier in other)
        {
            var radius = ReadRelativeRadius(edge.Circle, carrier.Circle);
            if (!double.IsFinite(radius) || (radius > 0 && chord <= 2 * Math.Sqrt(2 * radius * tolerance)))
                return null;
            var meet = FindContacts(edge, carrier, start, end, tolerance, sineTolerance);
            if (meet.Kind != AnalyticCarrierMeeting.Points)
                return null;
            foreach (var point in meet.Points.Span)
                if (IsOnStretch(edge, start, middle, end, point, tolerance))
                    points.Add(point);
        }
        return [.. points];
    }

    private static double ReadRelativeRadius(Circle3d? first, Circle3d? second)
    {
        var r1 = first?.Radius ?? 0;
        var r2 = second?.Radius ?? 0;
        var maximum = Math.Max(r1, r2);
        if (r1 == 0 || r2 == 0)
            return maximum;
        var difference = Math.Abs(r1 - r2);
        return difference <= Line3d.EffectiveZero * maximum ? double.PositiveInfinity :
            Math.Max(maximum, Math.Min(r1, r2) / difference * maximum);
    }

    private static AnalyticCarrierContacts FindLineContacts(Line3d edge, Line3d other, Point3d start, Point3d end,
        double tolerance, double sineTolerance)
    {
        if (edge.Direction.Cross(other.Direction).Length <= sineTolerance)
        {
            var a = start.OffsetFrom(Foot(other, start));
            var b = end.OffsetFrom(Foot(other, end));
            if (a.Length <= tolerance && b.Length <= tolerance)
                return new(AnalyticCarrierMeeting.Coincident);
            return a.Length > tolerance && b.Length > tolerance && a.Dot(b) > 0
                ? new(AnalyticCarrierMeeting.Points)
                : default;
        }
        if (edge.FindClosestApproach(other) is not { } approach)
            return default;
        var gap = approach.FirstPoint.OffsetFrom(approach.SecondPoint).Length;
        return gap <= tolerance ? Points(approach.FirstPoint) : new(AnalyticCarrierMeeting.Points);
    }

    private static AnalyticCarrierContacts FindLineCircleContacts(Line3d line, Circle3d circle, bool edgeIsLine,
        double tolerance, double sineTolerance)
    {
        var center = circle.Center;
        var normal = circle.Frame.ZAxis;
        var radius = circle.Radius;
        var dn = line.Direction.Dot(normal);
        if (Math.Abs(dn) <= sineTolerance)
        {
            var s = center.OffsetFrom(line.Origin).Dot(line.Direction);
            var reach = radius + tolerance;
            var h1 = line.Evaluate(s - reach).OffsetFrom(center).Dot(normal);
            var h2 = line.Evaluate(s + reach).OffsetFrom(center).Dot(normal);
            if (!double.IsFinite(h1) || !double.IsFinite(h2))
                return default;
            if (Math.Abs(h1) > tolerance && Math.Abs(h2) > tolerance && Math.Sign(h1) == Math.Sign(h2))
                return new(AnalyticCarrierMeeting.Points);
            var lift = Math.Max(Math.Abs(h1), Math.Abs(h2));
            if (lift > tolerance)
                return default;
            var onLine = line.Evaluate(s);
            var planar = onLine.Along(normal, -onLine.OffsetFrom(center).Dot(normal));
            var foot = Foot(new(planar, line.Direction), center);
            var distance = foot.OffsetFrom(center).Length;
            if (distance > radius + tolerance + lift)
                return new(AnalyticCarrierMeeting.Points);
            if (distance >= radius)
                return Project(foot);
            var half = Math.Sqrt((radius - distance) * (radius + distance));
            return Project(foot.Along(line.Direction, -half), foot.Along(line.Direction, half));
        }

        var crossing = line.Evaluate(center.OffsetFrom(line.Origin).Dot(normal) / dn);
        var arm = crossing.OffsetFrom(center);
        var gap = Math.Abs(arm.Length - radius);
        if (!double.IsFinite(gap))
            return default;
        if (gap > tolerance + tolerance / Math.Abs(dn))
            return new(AnalyticCarrierMeeting.Points);
        if (gap > tolerance)
            return default;
        var projected = line.Direction.Subtract(normal.Scale(dn));
        if (projected.TryGetLengthAndDirection(out var length, out var unit))
        {
            var window = tolerance / Math.Abs(dn) * length;
            var foot = -arm.Dot(unit);
            var awaySquared = arm.LengthSquared - foot * foot;
            var inside = radius - tolerance;
            var innerSquared = inside * inside - awaySquared;
            if (!double.IsFinite(window) || !double.IsFinite(innerSquared) ||
                (inside > 0 && innerSquared > 0 && Math.Abs(foot) + Math.Sqrt(innerSquared) <= window))
                return default;
        }
        return Project(crossing);

        AnalyticCarrierContacts Project(params Point3d[] candidates)
        {
            if (!edgeIsLine)
                for (var i = 0; i < candidates.Length; i++)
                {
                    var direction = candidates[i].OffsetFrom(center);
                    if (!direction.TryGetLengthAndDirection(out var distance, out var unit) || distance <= Line3d.EffectiveZero)
                        return default;
                    candidates[i] = center.Along(unit, radius);
                }
            return Points(candidates);
        }
    }

    private static AnalyticCarrierContacts FindCircleContacts(Circle3d edge, Circle3d other, double tolerance, double sineTolerance)
    {
        var normal = edge.Frame.ZAxis;
        var tilt = normal.Cross(other.Frame.ZAxis).Length;
        var delta = other.Center.OffsetFrom(edge.Center);
        var height = delta.Dot(normal);
        var lift = Math.Abs(height) + 2 * other.Radius * tilt;
        if (tilt > sineTolerance || !(lift <= tolerance))
            return default;
        var band = tolerance + lift;
        var inPlane = delta.Subtract(normal.Scale(height));
        var distance = inPlane.Length;
        var radii = Math.Abs(edge.Radius - other.Radius);
        if (distance <= band && radii <= band)
            return new(AnalyticCarrierMeeting.Coincident);
        if (distance <= Line3d.EffectiveZero || distance > edge.Radius + other.Radius + band || distance < radii - band)
            return new(AnalyticCarrierMeeting.Points);
        var unit = inPlane.Divide(distance);
        var along = (distance * distance + (edge.Radius - other.Radius) * (edge.Radius + other.Radius)) / (2 * distance);
        if (Math.Abs(along) >= edge.Radius)
            return Points(edge.Center.Along(unit, Math.CopySign(edge.Radius, along)));
        var offset = Math.Sqrt((edge.Radius - along) * (edge.Radius + along));
        var basePoint = edge.Center.Along(unit, along);
        var across = normal.Cross(unit);
        return Points(basePoint.Along(across, -offset), basePoint.Along(across, offset));
    }

    private static AnalyticCarrierContacts Points(params Point3d[] points) =>
        points.All(point => point.IsFinite) ? new(AnalyticCarrierMeeting.Points, points) : default;

    private static Point3d Foot(Line3d line, Point3d point) => line.Evaluate(point.OffsetFrom(line.Origin).Dot(line.Direction));

    private static double Wrap(double angle)
    {
        var wrapped = angle % Math.Tau;
        return wrapped < 0 ? wrapped + Math.Tau : wrapped;
    }
}
