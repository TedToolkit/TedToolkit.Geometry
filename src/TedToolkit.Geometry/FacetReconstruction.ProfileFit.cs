// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's certified circular and polygon fit in mesh_reconstruction/mod.rs. See NOTICE.

namespace TedToolkit.Geometry;

internal static partial class FacetReconstruction
{
    private const double MaximumChordAngle = Math.PI / 6 + 1e-8;
    private const int MaximumArcFitWork = 4_000_000;

    internal static PlanarProfileLoop FitSectionRing(Vector2d[] input, double tolerance, double epsilon)
    {
        if (FitSectionCircle(input, tolerance, epsilon) is { } circle)
            return new([circle]);
        var points = RemoveStraightCorners(input, epsilon);
        if (points.Length < 5)
            return SectionPolygon(points);
        var start = SharpestCorner(points);
        var ring = new Vector2d[points.Length + 1];
        for (var i = 0; i < ring.Length; i++)
            ring[i] = points[(start + i) % points.Length];
        var work = 0;
        var segments = new List<PlanarProfileSegment>();
        var at = 0;
        while (at < points.Length)
        {
            (int End, ProfileArc Arc)? fitted = null;
            for (var end = at + 4; end <= points.Length; end++)
            {
                var count = end - at + 1;
                work += 2 * count;
                if (work > MaximumArcFitWork)
                    return SectionPolygon(points);
                if (FitSectionArc(ring.AsSpan(at, count), tolerance, epsilon) is not { } arc)
                    break;
                fitted = (end, arc);
            }
            if (fitted is { } run)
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
        return new([.. segments]);
    }

    internal static PlanarProfileLoop SectionPolygon(Vector2d[] points) =>
        new([.. Enumerable.Range(0, points.Length).Select(i => SectionLine(points[i], points[(i + 1) % points.Length]))]);

    private static ProfileLine SectionLine(Vector2d a, Vector2d b) => new(new(a.X, a.Y), new(b.X, b.Y));

    private static ProfileArc? FitSectionCircle(Vector2d[] points, double tolerance, double epsilon)
    {
        if (points.Length < 12)
            return null;
        var a = points[0];
        var u = points[points.Length / 3] - a;
        var v = points[2 * points.Length / 3] - a;
        var determinant = 2 * u.Cross(v);
        if (Math.Abs(determinant) <= epsilon * epsilon)
            return null;
        var center = a + new Vector2d(v.Y * u.LengthSquared - u.Y * v.LengthSquared,
            u.X * v.LengthSquared - v.X * u.LengthSquared) * (1 / determinant);
        var radius = (a - center).Length;
        if (!double.IsFinite(radius) || radius <= epsilon || points.Any(point => Math.Abs((point - center).Length - radius) > 3 * epsilon))
            return null;
        var direction = 0d;
        var sweep = 0d;
        for (var i = 0; i < points.Length; i++)
        {
            var first = points[i] - center;
            var next = points[(i + 1) % points.Length] - center;
            if (!TryCertifiedChord(first, next, radius, tolerance - 10 * epsilon, ref direction, ref sweep))
                return null;
        }
        return Math.Abs(Math.Abs(sweep) - Math.Tau) <= 1e-7 ? new(new(center.X, center.Y), radius, 0, Math.Tau) : null;
    }

    private static Vector2d[] RemoveStraightCorners(Vector2d[] points, double epsilon)
    {
        var corners = points.ToList();
        var limit = epsilon / corners.Count;
        while (corners.Count > 3)
        {
            var removed = false;
            for (var i = 0; i < corners.Count; i++)
            {
                var previous = corners[(i + corners.Count - 1) % corners.Count];
                var next = corners[(i + 1) % corners.Count];
                if (SegmentDistance(previous, next, corners[i]) > limit)
                    continue;
                corners.RemoveAt(i);
                removed = true;
                break;
            }
            if (!removed)
                break;
        }
        return [.. corners];
    }

    private static int SharpestCorner(Vector2d[] points)
    {
        var corner = 0;
        var sharpness = -1d;
        for (var i = 0; i < points.Length; i++)
        {
            var previous = points[i] - points[(i + points.Length - 1) % points.Length];
            var next = points[(i + 1) % points.Length] - points[i];
            var turn = Math.Abs(Math.Atan2(previous.Cross(next), previous.Dot(next)));
            if (turn >= sharpness)
            {
                sharpness = turn;
                corner = i;
            }
        }
        return corner;
    }

    private static ProfileArc? FitSectionArc(ReadOnlySpan<Vector2d> points, double tolerance, double epsilon)
    {
        var first = points[0];
        var last = points[^1];
        var chord = last - first;
        var length = chord.Length;
        if (length <= 10 * epsilon)
            return null;
        var mean = default(Vector2d);
        foreach (var point in points)
            mean += point;
        mean *= 1d / points.Length;
        var (xx, xy, yy, xq, yq) = (0d, 0d, 0d, 0d, 0d);
        foreach (var point in points)
        {
            var d = point - mean;
            var q = d.LengthSquared;
            xx += d.X * d.X;
            xy += d.X * d.Y;
            yy += d.Y * d.Y;
            xq += d.X * q;
            yq += d.Y * q;
        }
        var determinant = xx * yy - xy * xy;
        if (Math.Abs(determinant) <= (xx + yy) * (xx + yy) * 1e-10)
            return null;
        var seed = mean + new Vector2d(yy * xq - xy * yq, xx * yq - xy * xq) * (0.5 / determinant);
        var normal = new Vector2d(-chord.Y, chord.X) * (1 / length);
        var midpoint = (first + last) * .5;
        var center = midpoint + normal * (seed - midpoint).Dot(normal);
        var radius = (center - first).Length;
        if (!double.IsFinite(radius) || radius <= epsilon)
            return null;
        var residual = 0d;
        foreach (var point in points)
            residual = Math.Max(residual, Math.Abs((point - center).Length - radius));
        if (residual > 5 * epsilon)
            return null;
        var direction = 0d;
        var sweep = 0d;
        for (var i = 1; i < points.Length; i++)
            if (!TryCertifiedChord(points[i - 1] - center, points[i] - center, radius, tolerance - residual - 10 * epsilon,
                    ref direction, ref sweep))
                return null;
        if (Math.Abs(sweep) < .04 || Math.Abs(sweep) > Math.Tau - .01)
            return null;
        var start = Math.Atan2(first.Y - center.Y, first.X - center.X);
        return new(new(center.X, center.Y), radius, start, sweep);
    }

    private static bool TryCertifiedChord(Vector2d a, Vector2d b, double radius, double allowance, ref double direction, ref double sweep)
    {
        var angle = Math.Atan2(a.Cross(b), a.Dot(b));
        if (direction == 0)
            direction = Math.Sign(angle);
        if (angle * direction <= 0 || Math.Abs(angle) > MaximumChordAngle || radius * (1 - Math.Cos(angle * .5)) > allowance)
            return false;
        sweep += angle;
        return true;
    }
}
