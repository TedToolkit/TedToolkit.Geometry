// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts hinted circular-run fitting and junctions in SolidCore's mesh_reconstruction/curves.rs. See NOTICE.

namespace TedToolkit.Geometry;

internal static partial class FacetReconstruction
{
    private static PlanarProfileLoop FitWithCircleHints(Vector2d[] points, SectionCircle[] models, double tolerance, double epsilon)
    {
        var original = FitSectionRing(points, tolerance, epsilon);
        if (points.Length < 5 || models.Length == 0)
            return original;
        var clean = RemoveStraightCorners(points, epsilon);
        var n = clean.Length;
        var start = SharpestCorner(clean);
        var ring = new Vector2d[n + 1];
        for (var i = 0; i <= n; i++)
            ring[i] = clean[(i + start) % n];
        foreach (var model in models)
        {
            if (FitHintedArc(ring, model, tolerance, epsilon) is { } round && Math.Abs(Math.Abs(round.SweepRadians) - Math.Tau) < 1e-5)
                return new([round with { StartAngleRadians = 0, SweepRadians = Math.Tau }]);
        }
        var segments = new List<PlanarProfileSegment>();
        var vertices = new List<Vector2d>();
        var at = 0;
        var work = 0;
        while (at < n)
        {
            (int End, ProfileArc Arc)? best = null;
            foreach (var model in models)
            for (var end = at + 4; end <= n; end++)
            {
                var count = end - at + 1;
                work += count * 2;
                if (work > MaximumArcFitWork)
                    return original;
                if (FitHintedArc(ring.AsSpan(at, count), model, tolerance, epsilon) is not { } arc)
                    break;
                if (best is null || end > best.Value.End)
                    best = (end, arc);
            }
            vertices.Add(ring[at]);
            if (best is { } run)
            {
                segments.Add(run.Arc);
                at = run.End;
            }
            else
            {
                segments.Add(SectionLine(ring[at], ring[at + 1]));
                at++;
            }
        }
        var junctions = new Vector2d[segments.Count];
        for (var i = 0; i < segments.Count; i++)
        {
            var previous = segments[(i + segments.Count - 1) % segments.Count];
            if (ReadHintedJoin(previous, segments[i], vertices[i], tolerance) is not { } joint)
                return original;
            junctions[i] = joint;
        }
        for (var i = 0; i < segments.Count; i++)
        {
            var (a, b) = (junctions[i], junctions[(i + 1) % junctions.Length]);
            if (segments[i] is not ProfileArc arc)
            {
                segments[i] = SectionLine(a, b);
                continue;
            }
            var center = new Vector2d(arc.Center.X, arc.Center.Y);
            var from = Angle(a - center);
            var to = Angle(b - center);
            var sign = Math.Sign(arc.SweepRadians);
            segments[i] = arc with { StartAngleRadians = from, SweepRadians = sign * PositiveTurn(sign * (to - from)) };
        }
        return new([.. segments]);
    }

    private static ProfileArc? FitHintedArc(ReadOnlySpan<Vector2d> points, SectionCircle model, double tolerance, double epsilon)
    {
        if (points.Length < 5)
            return null;
        var residual = 0d;
        foreach (var p in points)
            residual = Math.Max(residual, Math.Abs((p - model.Center).Length - model.Radius));
        var allowance = tolerance - residual - 10 * epsilon;
        if (allowance < 0)
            return null;
        var sweep = 0d;
        var direction = 0d;
        for (var i = 1; i < points.Length; i++)
            if (!TryCertifiedChord(points[i - 1] - model.Center, points[i] - model.Center, model.Radius, allowance,
                    ref direction, ref sweep))
                return null;
        return new(new(model.Center.X, model.Center.Y), model.Radius, Angle(points[0] - model.Center), sweep);
    }

    private static Vector2d? ReadHintedJoin(PlanarProfileSegment first, PlanarProfileSegment second, Vector2d near, double tolerance)
    {
        if (first is ProfileArc a && second is ProfileArc b)
        {
            var center = new Vector2d(a.Center.X, a.Center.Y);
            var delta = new Vector2d(b.Center.X, b.Center.Y) - center;
            var length = delta.Length;
            if (length < 1e-7 && Math.Abs(a.Radius - b.Radius) < 1e-7)
                return (near - center).TryUnitize(out var radial) ? center + radial * a.Radius : null;
            if (length <= 1e-12)
                return null;
            var along = (a.Radius * a.Radius - b.Radius * b.Radius + length * length) / (2 * length);
            var heightSquared = a.Radius * a.Radius - along * along;
            if (heightSquared < -1e-9)
                return null;
            var unit = delta * (1 / length);
            var middle = center + unit * along;
            var height = new Vector2d(-unit.Y, unit.X) * Math.Sqrt(Math.Max(0, heightSquared));
            return Closest(middle + height, middle - height, near, tolerance);
        }
        if (first is not ProfileArc && second is not ProfileArc)
            return near;
        var circle = first is ProfileArc firstArc ? firstArc : (ProfileArc)second;
        var line = first is ProfileArc ? second : first;
        if (!line.End.OffsetFrom(line.Start).TryUnitize(out var direction))
            return null;
        var origin = new Vector2d(line.Start.X, line.Start.Y);
        var offset = origin - new Vector2d(circle.Center.X, circle.Center.Y);
        var t = -offset.Dot(direction);
        var squared = circle.Radius * circle.Radius - offset.LengthSquared + t * t;
        if (squared < -1e-9)
            return null;
        var h = Math.Sqrt(Math.Max(0, squared));
        return Closest(origin + direction * (t + h), origin + direction * (t - h), near, tolerance);
    }

    private static Vector2d? Closest(Vector2d a, Vector2d b, Vector2d near, double tolerance)
    {
        var distanceA = (a - near).Length;
        var distanceB = (b - near).Length;
        return Math.Min(distanceA, distanceB) <= tolerance ? distanceA <= distanceB ? a : b : null;
    }

    private static double Angle(Vector2d point) => Math.Atan2(point.Y, point.X);

    private static double PositiveTurn(double angle)
    {
        var value = angle % Math.Tau;
        return value < 0 ? value + Math.Tau : value;
    }
}
