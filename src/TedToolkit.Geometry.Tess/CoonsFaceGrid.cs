// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-tess/src/mesher/coons.rs.

using Triangle = TedToolkit.Geometry.Tess.PlanarTriangulation.ChartTriangle;

namespace TedToolkit.Geometry.Tess;

internal static class CoonsFaceGrid
{
    private const double CornerTurn = .6;
    private const int MaximumLevel = 4096;
    private const int MaximumCandidates = 8;

    internal static FaceChartGrid? TryCreate(Point2d[] boundary, Point3d[] spatial, Vector2d scale,
        int pointLimit, double maximumLength, Func<Point2d, Point2d, bool>? isFine = null) =>
        FindCorners(boundary, scale) is [var a, var b, var c, var d]
            ? TryCreateAt(boundary, spatial, (a, b, c, d), pointLimit, maximumLength, isFine)
            : null;

    internal static FaceChartGrid? TryCreateBest(Point2d[] boundary, Point3d[] spatial, Vector2d scale,
        int pointLimit, double maximumLength)
    {
        var corners = FindCorners(boundary, scale);
        if (corners.Count is < 4 or > MaximumCandidates)
            return null;
        FaceChartGrid? best = null;
        var bestAngle = double.NegativeInfinity;
        for (var a = 0; a < corners.Count - 3; a++)
            for (var b = a + 1; b < corners.Count - 2; b++)
                for (var c = b + 1; c < corners.Count - 1; c++)
                    for (var d = c + 1; d < corners.Count; d++)
                    {
                        if (TryCreateAt(boundary, spatial, (corners[a], corners[b], corners[c], corners[d]),
                                pointLimit, maximumLength) is not { } candidate)
                            continue;
                        var angle = SmallestAngle(boundary, candidate, scale);
                        if (angle > bestAngle)
                            (best, bestAngle) = (candidate, angle);
                    }
        return best;
    }

    internal static FaceChartGrid? TryCreateAt(Point2d[] boundary, Point3d[] spatial, (int A, int B, int C, int D) corners,
        int pointLimit, double maximumLength, Func<Point2d, Point2d, bool>? isFine = null)
    {
        var (a, b, c, d) = corners;
        if ((uint)a >= (uint)boundary.Length || (uint)b >= (uint)boundary.Length || (uint)c >= (uint)boundary.Length ||
            (uint)d >= (uint)boundary.Length || Relative(b) <= 0 || Relative(b) >= Relative(c) || Relative(c) >= Relative(d) ||
            spatial.Length != boundary.Length || pointLimit < 1)
            return null;

        var bottom = CreateSide(spatial, a, b);
        var right = CreateSide(spatial, b, c);
        var top = Reverse(CreateSide(spatial, c, d));
        var left = Reverse(CreateSide(spatial, d, a));
        var ss = Lines(bottom, top, maximumLength);
        var ts = Lines(left, right, maximumLength);
        if (isFine is not null)
        {
            ss = Refine(ss, pointLimit, (x, y, across) => isFine(Blend(x, across), Blend(y, across)));
            ts = Refine(ts, pointLimit, (x, y, across) => isFine(Blend(across, x), Blend(across, y)));
        }
        if (ss.Length == 0 || ts.Length == 0)
            return null;

        // Each transition row contributes extra interior vertices beyond the tensor grid.
        var bottomTransition = TransitionCount(bottom, ss.Length);
        var rightTransition = TransitionCount(right, ts.Length);
        var topTransition = TransitionCount(top, ss.Length);
        var leftTransition = TransitionCount(left, ts.Length);
        var interiorCount = (long)ss.Length * ts.Length + bottomTransition + rightTransition + topTransition + leftTransition;
        if (interiorCount > pointLimit || interiorCount > int.MaxValue - boundary.Length)
            return null;

        var points = new List<Point2d>(boundary.Length + (int)interiorCount);
        points.AddRange(boundary);
        foreach (var t in ts)
            foreach (var s in ss)
                points.Add(Blend(s, t));

        var triangles = new List<Triangle>();
        for (var j = 0; j + 1 < ts.Length; j++)
            for (var i = 0; i + 1 < ss.Length; i++)
            {
                var first = Index(i, j);
                var across = Index(i + 1, j);
                var diagonal = Index(i + 1, j + 1);
                var next = Index(i, j + 1);
                triangles.Add(new(first, across, diagonal));
                triangles.Add(new(first, diagonal, next));
            }

        Join(bottom, Row(0), ss, bottomTransition, .5 * ts[0], horizontal: true, flip: false);
        Join(right, Column(ss.Length - 1), ts, rightTransition, .5 * (1 + ss[^1]), horizontal: false, flip: false);
        Join(top, Row(ts.Length - 1), ss, topTransition, .5 * (1 + ts[^1]), horizontal: true, flip: true);
        Join(left, Column(0), ts, leftTransition, .5 * ss[0], horizontal: false, flip: true);

        var positive = Area(triangles[0]) > 0;
        for (var i = 0; i < triangles.Count; i++)
        {
            var triangle = triangles[i];
            if (!(Area(triangle) * (positive ? 1 : -1) > 0))
                return null;
            if (!positive)
                triangles[i] = new(triangle.A, triangle.C, triangle.B);
        }
        return new(points.GetRange(boundary.Length, points.Count - boundary.Length).ToArray(), [.. triangles]);

        int Relative(int index) => index >= a ? index - a : boundary.Length - a + index;
        int Index(int i, int j) => boundary.Length + j * ss.Length + i;
        int[] Row(int j) => Enumerable.Range(0, ss.Length).Select(i => Index(i, j)).ToArray();
        int[] Column(int i) => Enumerable.Range(0, ts.Length).Select(j => Index(i, j)).ToArray();

        double Area(Triangle triangle)
        {
            var origin = points[triangle.A];
            return points[triangle.B].OffsetFrom(origin).Cross(points[triangle.C].OffsetFrom(origin));
        }

        Point2d Blend(double s, double t)
        {
            var bot = Along(bottom, boundary, s);
            var tp = Along(top, boundary, s);
            var l = Along(left, boundary, t);
            var r = Along(right, boundary, t);
            var p00 = boundary[a];
            var p10 = boundary[b];
            var p11 = boundary[c];
            var p01 = boundary[d];
            return new(Coordinate(bot.X, tp.X, l.X, r.X, p00.X, p10.X, p01.X, p11.X),
                Coordinate(bot.Y, tp.Y, l.Y, r.Y, p00.Y, p10.Y, p01.Y, p11.Y));

            double Coordinate(double low, double high, double start, double end, double c00, double c10, double c01, double c11) =>
                (1 - t) * low + t * high + (1 - s) * start + s * end -
                ((1 - s) * (1 - t) * c00 + s * (1 - t) * c10 + (1 - s) * t * c01 + s * t * c11);
        }

        void Join(Side side, int[] inner, double[] positions, int transition, double across, bool horizontal, bool flip)
        {
            if (transition == 0)
            {
                Zip(side, inner, positions, flip, triangles);
                return;
            }

            // Place the transition row halfway in the strip, with each end inside its corner diagonal.
            var start = .75 * positions[0];
            var end = 1 - .75 * (1 - positions[^1]);
            var nodes = new int[transition];
            var at = new double[nodes.Length];
            for (var i = 0; i < nodes.Length; i++)
            {
                var x = nodes.Length > 1 ? start + (end - start) * i / (nodes.Length - 1) : .5 * (start + end);
                at[i] = x;
                nodes[i] = points.Count;
                points.Add(horizontal ? Blend(x, across) : Blend(across, x));
            }
            Zip(side, nodes, at, flip, triangles);
            Zip(new(nodes, at, 0), inner, positions, flip, triangles);
            triangles.Add(Oriented(side.Nodes[0], nodes[0], inner[0], flip));
            triangles.Add(Oriented(side.Nodes[^1], inner[^1], nodes[^1], flip));
        }
    }

    private static int TransitionCount(Side side, int interiorLineCount)
    {
        var outerCount = side.Nodes.Length - 1;
        var innerCount = interiorLineCount + 1;
        var mean = (int)Math.Round(Math.Sqrt((double)outerCount * innerCount), MidpointRounding.AwayFromZero);
        return mean < 2 || mean == outerCount || mean == innerCount ? 0 : mean - 1;
    }

    private static List<int> FindCorners(Point2d[] boundary, Vector2d scale)
    {
        var corners = new List<int>();
        if (boundary.Length < 4)
            return corners;
        Point2d Scale(Point2d point) => new(point.X * scale.X, point.Y * scale.Y);
        var before = Scale(boundary[^1]);
        var current = Scale(boundary[0]);
        for (var i = 0; i < boundary.Length; i++)
        {
            var after = Scale(boundary[(i + 1) % boundary.Length]);
            var incoming = current.OffsetFrom(before);
            var outgoing = after.OffsetFrom(current);
            if (incoming == default || outgoing == default || Math.Abs(SignedAngle(incoming, outgoing)) > CornerTurn)
                corners.Add(i);
            (before, current) = (current, after);
        }
        return corners;
    }

    private static double SmallestAngle(Point2d[] boundary, FaceChartGrid grid, Vector2d scale)
    {
        Point2d At(int index)
        {
            var point = index < boundary.Length ? boundary[index] : grid.Interior[index - boundary.Length];
            return new(point.X * scale.X, point.Y * scale.Y);
        }
        var smallest = Math.PI;
        foreach (var (a, b, c) in grid.Triangles)
        {
            var (p, q, r) = (At(a), At(b), At(c));
            smallest = Math.Min(smallest, AngleAt(p, q, r));
            smallest = Math.Min(smallest, AngleAt(q, r, p));
            smallest = Math.Min(smallest, AngleAt(r, p, q));
        }
        return smallest;

        static double AngleAt(Point2d p, Point2d q, Point2d r) => Math.Abs(SignedAngle(q.OffsetFrom(p), r.OffsetFrom(p)));
    }

    private static double SignedAngle(Vector2d a, Vector2d b) => Math.Atan2(a.Cross(b), a.Dot(b));

    private static Side CreateSide(Point3d[] spatial, int start, int end)
    {
        var length = end > start ? end - start : spatial.Length - start + end;
        var nodes = new int[length + 1];
        var at = new double[nodes.Length];
        nodes[0] = start;
        for (var i = 1; i < nodes.Length; i++)
        {
            nodes[i] = (nodes[i - 1] + 1) % spatial.Length;
            var offset = spatial[nodes[i]].OffsetFrom(spatial[nodes[i - 1]]);
            var squared = offset.LengthSquared;
            // Match the reference ordering of near-tied parameters at normal scales.
            var lengthAt = squared is > 0 and < double.PositiveInfinity ? Math.Sqrt(squared) : offset.Length;
            at[i] = at[i - 1] + lengthAt;
        }
        var total = at[^1];
        for (var i = 1; i < at.Length; i++)
            at[i] = total > 0 ? at[i] / total : (double)i / length;
        return new(nodes, at, total);
    }

    private static Side Reverse(Side side)
    {
        Array.Reverse(side.Nodes);
        Array.Reverse(side.Positions);
        for (var i = 0; i < side.Positions.Length; i++)
            side.Positions[i] = 1 - side.Positions[i];
        return side;
    }

    private static Point2d Along(Side side, Point2d[] boundary, double parameter)
    {
        var low = 0;
        var high = side.Positions.Length;
        while (low < high)
        {
            var middle = low + (high - low) / 2;
            if (side.Positions[middle] < parameter)
                low = middle + 1;
            else
                high = middle;
        }
        var index = Math.Clamp(low, 1, side.Positions.Length - 1);
        var (a, b) = (side.Positions[index - 1], side.Positions[index]);
        var start = boundary[side.Nodes[index - 1]];
        var end = boundary[side.Nodes[index]];
        return start.Along(end.OffsetFrom(start), b > a ? Math.Clamp((parameter - a) / (b - a), 0, 1) : 0);
    }

    private static double[] Lines(Side a, Side b, double length)
    {
        if (a.Positions.Length == b.Positions.Length && a.Positions.Length > 2)
            return Enumerable.Range(1, a.Positions.Length - 2).Select(i => .5 * (a.Positions[i] + b.Positions[i])).ToArray();
        var size = length > 0 ? Math.Ceiling(.5 * (a.Length + b.Length) / length) : 1;
        var outer = Math.Max(a.Positions.Length, b.Positions.Length) - 1;
        var count = (int)Math.Clamp(Math.Max(outer, double.IsFinite(size) ? size : 1), 2, MaximumLevel);
        return Enumerable.Range(1, count - 1).Select(i => (double)i / count).ToArray();
    }

    private static double[] Refine(double[] lines, int maximumPoints, Func<double, double, double, bool> isFine)
    {
        ReadOnlySpan<double> stations = [0, .25, .5, .75, 1];
        var pending = new Stack<(double A, double B, int Depth)>();
        var end = 1d;
        for (var i = lines.Length - 1; i >= 0; i--)
        {
            pending.Push((lines[i], end, 0));
            end = lines[i];
        }
        pending.Push((0, end, 0));
        var output = new List<double>(lines.Length);
        while (pending.TryPop(out var span))
        {
            var fine = true;
            if (span.Depth < 16 && output.Count + 1 + pending.Count < maximumPoints)
            {
                foreach (var station in stations)
                {
                    if (isFine(span.A, span.B, station))
                        continue;
                    fine = false;
                    break;
                }
            }
            if (fine)
            {
                if (span.B is > 0 and < 1)
                    output.Add(span.B);
                continue;
            }
            var middle = .5 * (span.A + span.B);
            pending.Push((middle, span.B, span.Depth + 1));
            pending.Push((span.A, middle, span.Depth + 1));
        }
        return [.. output];
    }

    private static void Zip(Side side, int[] inner, double[] at, bool flip, List<Triangle> triangles)
    {
        var a = 0;
        var b = 0;
        var outer = side.Nodes;
        while (a + 1 < outer.Length || b + 1 < inner.Length)
        {
            var advanceOuter = a + 1 < outer.Length && (b + 1 == inner.Length || side.Positions[a + 1] <= at[b + 1]);
            triangles.Add(Oriented(outer[a], advanceOuter ? outer[a + 1] : inner[b + 1], inner[b], flip));
            if (advanceOuter)
                a++;
            else
                b++;
        }
    }

    private static Triangle Oriented(int a, int b, int c, bool flip) => flip ? new(a, c, b) : new(a, b, c);

    private readonly record struct Side(int[] Nodes, double[] Positions, double Length);
}
