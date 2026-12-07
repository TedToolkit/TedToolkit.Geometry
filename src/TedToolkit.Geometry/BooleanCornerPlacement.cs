// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts minimax_centre and enclosing_ball_centre in boolean/merge/p1.rs.

namespace TedToolkit.Geometry;

internal static class BooleanCornerPlacement
{
    private const int MaximumSteps = 64;
    private const int MaximumPoints = 4096;

    internal static Point3d? FindCandidate(Point3d start, double mergeDistance, Func<Point3d, Point3d[]?> nearestPoints,
        CancellationToken cancellationToken)
    {
        var point = start;
        for (var i = 0; i < MaximumSteps; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (nearestPoints(point) is not { Length: > 0 } feet ||
                FindEnclosingCenter(feet, mergeDistance, cancellationToken) is not { } next)
                return null;
            var step = next.OffsetFrom(point).Length;
            var stop = step <= 1e-12 * (1 + point.OffsetFrom(default).Length);
            point = next;
            if (stop)
                break;
        }
        return point;
    }

    internal static Point3d? FindEnclosingCenter(ReadOnlySpan<Point3d> points, double mergeDistance, CancellationToken cancellationToken)
    {
        var distinct = new List<Point3d>();
        foreach (var point in points)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!point.IsFinite)
                return null;
            if (distinct.Any(other => point.OffsetFrom(other).Length <= mergeDistance))
                continue;
            if (distinct.Count == MaximumPoints)
                return null;
            distinct.Add(point);
        }
        if (distinct.Count == 0)
            return null;

        // Keep the support set at four points without recursion on the number of feet.
        var ball = new Ball(distinct[0], 0);
        for (var i = 1; i < distinct.Count; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var a = distinct[i];
            if (ball.Contains(a))
                continue;
            ball = new(a, 0);
            for (var j = 0; j < i; j++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var b = distinct[j];
                if (ball.Contains(b))
                    continue;
                ball = Through(a.Midpoint(b), a);
                for (var k = 0; k < j; k++)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var c = distinct[k];
                    if (ball.Contains(c))
                        continue;
                    if (ReadCircleCenter(a, b, c) is not { } circle)
                        return null;
                    ball = Through(circle, a);
                    for (var l = 0; l < k; l++)
                    {
                        cancellationToken.ThrowIfCancellationRequested();
                        var d = distinct[l];
                        if (ball.Contains(d))
                            continue;
                        if (ReadSphereCenter(a, b, c, d) is not { } sphere)
                            return null;
                        ball = Through(sphere, a);
                    }
                }
            }
        }
        return ball.Center.IsFinite && double.IsFinite(ball.Radius) && distinct.All(ball.Contains) ? ball.Center : null;

        static Ball Through(Point3d center, Point3d support) => new(center, center.OffsetFrom(support).Length);
    }

    private static Point3d? ReadCircleCenter(Point3d a, Point3d b, Point3d c)
    {
        var u = b.OffsetFrom(a);
        var v = c.OffsetFrom(a);
        var n = u.Cross(v);
        var squared = n.Dot(n);
        var uu = u.Dot(u);
        var vv = v.Dot(v);
        if (!(squared > 1e-24 * uu * vv && double.IsFinite(squared)))
            return null;
        var offset = n.Cross(u).Scale(vv).Add(v.Cross(n).Scale(uu)).Scale(.5 / squared);
        return a.Along(offset, 1);
    }

    private static Point3d? ReadSphereCenter(Point3d a, Point3d b, Point3d c, Point3d d)
    {
        var u = b.OffsetFrom(a);
        var v = c.OffsetFrom(a);
        var w = d.OffsetFrom(a);
        var determinant = u.Dot(v.Cross(w));
        if (!(Math.Abs(determinant) > 1e-12 * u.Length * v.Length * w.Length && double.IsFinite(determinant)))
            return null;
        var offset = v.Cross(w).Scale(u.Dot(u)).Add(w.Cross(u).Scale(v.Dot(v))).Add(u.Cross(v).Scale(w.Dot(w)))
            .Scale(.5 / determinant);
        return a.Along(offset, 1);
    }

    private readonly record struct Ball(Point3d Center, double Radius)
    {
        internal bool Contains(Point3d point) => point.OffsetFrom(Center).Length <= Radius * (1 + 1e-12) +
            CertifiedGeometry.Gamma(8) * Math.Max(point.MaximumMagnitude, Center.MaximumMagnitude);
    }
}
