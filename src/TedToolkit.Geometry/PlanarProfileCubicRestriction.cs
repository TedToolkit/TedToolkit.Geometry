// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-kernel/src/prism/profile.rs::Seg2::cubic_contains.

namespace TedToolkit.Geometry;

internal static class PlanarProfileCubicRestriction
{
    internal static bool CubicContains(PlanarProfileSegment source, PlanarProfileSegment piece)
    {
        if (source is not ProfileBezier { Controls.Length: 4 } cubic ||
            piece is not ProfileBezier { Controls.Length: 4 } restriction)
            return false;
        var controls = cubic.Controls;
        var points = restriction.Controls;
        if (controls.Any(point => !point.IsFinite) || points.Any(point => !point.IsFinite))
            return false;

        var hull = Bounds2d.Empty;
        foreach (var point in controls)
            hull = hull.Include(point);
        const double machineEpsilon = 2.2204460492503131e-16;
        var scale = Math.Max(1, Math.Max(hull.Min.OffsetFrom(default).Length, hull.Max.OffsetFrom(default).Length));
        var tolerance = Math.Min(128 * machineEpsilon * scale, 1e-9);
        var a = points[0];
        var b = points[1];
        var c = points[2];
        var d = points[3];
        if (!hull.Contains(a, tolerance) || !hull.Contains(d, tolerance))
            return false;

        var ends = Parameters(d, d.OffsetFrom(c));
        foreach (var u in Parameters(a, b.OffsetFrom(a)))
        {
            if (!(Blossom(u, u, u).DistanceTo(a) <= tolerance))
                continue;
            foreach (var v in ends)
            {
                // All four restricted controls must agree; endpoint roots only propose the parameters.
                if (u != v && Blossom(v, v, v).DistanceTo(d) <= tolerance &&
                    Blossom(u, u, v).DistanceTo(b) <= tolerance && Blossom(u, v, v).DistanceTo(c) <= tolerance)
                    return true;
            }
        }
        return false;

        List<double> Parameters(Point2d point, Vector2d tangent)
        {
            // Use the faster-changing coordinate at this end; only a zero tangent uses the entire hull.
            var direction = tangent == default ? hull.Max.OffsetFrom(hull.Min) : tangent;
            var useX = Math.Abs(direction.X) >= Math.Abs(direction.Y);
            var coordinate = useX ? point.X : point.Y;
            Span<double> coefficients = stackalloc double[4];
            for (var i = 0; i < coefficients.Length; i++)
                coefficients[i] = (useX ? controls[i].X : controls[i].Y) - coordinate;
            // Roundoff can move an endpoint root off the segment, so always propose both span ends.
            List<double> roots = [0, 1];
            var work = 128;
            AppendBernsteinRoots(coefficients, 0, 1, 48, ref work, roots);
            return roots;
        }

        Point2d Blossom(double s, double t, double u)
        {
            var ab = Lerp(controls[0], controls[1], s);
            var bc = Lerp(controls[1], controls[2], s);
            var cd = Lerp(controls[2], controls[3], s);
            return Lerp(Lerp(ab, bc, t), Lerp(bc, cd, t), u);
        }

        static Point2d Lerp(Point2d p, Point2d q, double fraction) => p.Along(q.OffsetFrom(p), fraction);
    }

    // Adapts solidcore-kernel/src/query/tangent_edge.rs::bernstein_roots and bernstein_roots_between.
    // Split-point roots belong to the parent interval and are emitted once between the two children.
    internal static bool AppendBernsteinRoots(ReadOnlySpan<double> coefficients, double lo, double hi,
        int depth, ref int work, List<double> roots)
    {
        if (coefficients.IsEmpty)
            return true;
        if (coefficients[0] == 0)
            roots.Add(lo);
        var isolated = AppendInteriorRoots(coefficients, lo, hi, depth, ref work, roots);
        if (coefficients[^1] == 0)
            roots.Add(hi);
        return isolated;
    }

    private static bool AppendInteriorRoots(ReadOnlySpan<double> coefficients, double lo, double hi,
        int depth, ref int work, List<double> roots)
    {
        if (coefficients.IsEmpty)
            return true;
        var first = coefficients[0];
        var last = coefficients[^1];
        bool? previousSign = null;
        var changes = 0;
        foreach (var coefficient in coefficients)
        {
            if (coefficient == 0)
                continue;
            var sign = coefficient > 0;
            if (previousSign is { } previous && previous != sign)
                changes++;
            previousSign = sign;
        }
        if (changes == 0)
            return true;
        if (changes == 1 && first != 0 && last != 0)
        {
            var a = 0d;
            var b = 1d;
            for (var i = 0; i < 64; i++)
            {
                var m = .5 * (a + b);
                if (!(m > a && m < b))
                    break;
                if ((BernsteinValue(coefficients, m) > 0) == (first > 0))
                    a = m;
                else
                    b = m;
            }
            roots.Add(lo + (hi - lo) * .5 * (a + b));
            return true;
        }
        if (depth == 0 || work == 0)
        {
            // When isolation runs out of steps the interval ends remain possible candidates;
            // the caller still requires the blossom proof for the whole restriction.
            roots.Add(lo);
            roots.Add(hi);
            return false;
        }
        work--;
        var mid = .5 * (lo + hi);
        var left = new double[coefficients.Length];
        var right = new double[coefficients.Length];
        var row = coefficients.ToArray();
        for (var i = 0; i < coefficients.Length; i++)
        {
            left[i] = row[0];
            right[^(i + 1)] = row[coefficients.Length - i - 1];
            for (var j = 0; j < coefficients.Length - i - 1; j++)
                row[j] = .5 * (row[j] + row[j + 1]);
        }
        var leftIsolated = AppendInteriorRoots(left, lo, mid, depth - 1, ref work, roots);
        if (left[^1] == 0)
            roots.Add(mid);
        var rightIsolated = AppendInteriorRoots(right, mid, hi, depth - 1, ref work, roots);
        return leftIsolated && rightIsolated;
    }

    private static double BernsteinValue(ReadOnlySpan<double> coefficients, double s)
    {
        Span<double> row = stackalloc double[coefficients.Length];
        coefficients.CopyTo(row);
        for (var count = row.Length - 1; count > 0; count--)
        for (var i = 0; i < count; i++)
            row[i] = row[i] * (1 - s) + row[i + 1] * s;
        return row[0];
    }
}
