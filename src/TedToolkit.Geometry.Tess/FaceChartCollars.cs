// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-tess/src/mesher/collar.rs.

using End = TedToolkit.Geometry.Tess.FaceChartPieces.End;
using Segment = TedToolkit.Geometry.Tess.FaceChartPieces.Segment;
using Stop = TedToolkit.Geometry.Tess.FaceChartTraces.StopKind;

namespace TedToolkit.Geometry.Tess;

internal static class FaceChartCollars
{
    internal static Segment[]? Create(List<Point2d> boundary, int[][] loops, Vector2d scale, double seed, bool flat)
    {
        if (loops.Length == 0 || loops.Any(loop => loop.Length < 3) || !(scale.X > 0 && scale.Y > 0) ||
            !double.IsFinite(scale.X) || !double.IsFinite(scale.Y))
            return null;
        var points = boundary.ConvertAll(Metric);
        if (points.Any(p => !p.IsFinite))
            return null;
        var outline = 0;
        var area = 0d;
        for (var i = 0; i < loops.Length; i++)
        {
            var occupied = Math.Abs(Area(loops[i]));
            if (occupied >= area)
                (outline, area) = (i, occupied);
        }
        var outer = loops[outline];
        var outerBox = Box(outer);
        var holes = loops.Where((_, i) => i != outline).ToArray();
        var snap = .25 * seed;
        var segments = new List<Segment>();
        if (holes.Length == 0)
        {
            var domain = Array.ConvertAll(outer, i => boundary[i]).ToList();
            if (FaceChartTraces.FromBoundary(domain, [Enumerable.Range(0, outer.Length).ToArray()], scale, snap).Length > 0 ||
                Supports(points, outer, outerBox) is not { } supports)
                return null;
            var centre = outerBox.Midpoint;
            var corners = Array.ConvertAll(supports, i => Unmetric(centre.Along(points[i].OffsetFrom(centre), .5)));
            AddSides(outer, supports, corners);
            AddSpokes(supports, corners);
            return [.. segments];
        }

        var boxes = Array.ConvertAll(holes, Box);
        if (holes.Length == 1 && TooNarrow(boxes[0], outerBox, seed))
        {
            var inner = Supports(points, holes[0], boxes[0]);
            var supports = Supports(points, outer, outerBox);
            if (inner is null || supports is null)
                return null;
            for (var i = 0; i < 4; i++)
                segments.Add(new(End.Boundary(inner[i]), End.Boundary(supports[i])));
            return [.. segments];
        }

        var squares = new Point2d[holes.Length][];
        var picks = new int[holes.Length][];
        for (var i = 0; i < boxes.Length; i++)
        {
            var box = boxes[i];
            var corners = Corners(box);
            var clearance = double.PositiveInfinity;
            for (var j = 0; j < outer.Length; j++)
            {
                var a = points[outer[j]];
                var b = points[outer[(j + 1) % outer.Length]];
                clearance = Math.Min(clearance, BoxDistance(a, box));
                foreach (var corner in corners)
                    clearance = Math.Min(clearance, SegmentDistance(corner, a, b));
            }
            for (var j = 0; j < boxes.Length; j++)
                if (i != j)
                {
                    var other = boxes[j];
                    var x = Math.Max(0, Math.Max(other.Min.X - box.Max.X, box.Min.X - other.Max.X));
                    var y = Math.Max(0, Math.Max(other.Min.Y - box.Max.Y, box.Min.Y - other.Max.Y));
                    clearance = Math.Min(clearance, .5 * double.Hypot(x, y));
                }
            var margin = .5 * clearance;
            if (!(margin > 0 && double.IsFinite(margin)) || Supports(points, holes[i], box) is not { } supports)
                return null;
            squares[i] = Array.ConvertAll(Corners(new(box.Min.X - margin, box.Min.Y - margin,
                box.Max.X + margin, box.Max.Y + margin)), Unmetric);
            picks[i] = supports;
        }

        for (var i = 0; i < holes.Length; i++)
            AddSides(holes[i], picks[i], squares[i]);
        for (var i = 0; i < holes.Length; i++)
            AddSpokes(picks[i], squares[i]);

        var boundaryAndSquares = Array.ConvertAll(outer, i => boundary[i]).ToList();
        var outlines = new int[squares.Length + 1][];
        outlines[0] = Enumerable.Range(0, outer.Length).ToArray();
        for (var i = 0; i < squares.Length; i++)
        {
            outlines[i + 1] = Enumerable.Range(boundaryAndSquares.Count, 4).ToArray();
            boundaryAndSquares.AddRange(squares[i]);
        }
        var traces = FaceChartTraces.FromBoundary(boundaryAndSquares, outlines, scale, snap);
        var firstTrace = segments.Count;
        foreach (var trace in traces)
        {
            var start = trace.Source < outer.Length
                ? End.Boundary(outer[trace.Source])
                : End.Interior(boundaryAndSquares[trace.Source]);
            var stop = trace.Termination;
            var end = stop.Kind switch
            {
                Stop.Trace => End.On(firstTrace + stop.FirstIndex, trace.End),
                Stop.HeadOn => End.Interior(Midpoint(trace.End, traces[stop.FirstIndex].End)),
                _ => StopAtBoundary(stop.FirstIndex, stop.SecondIndex, trace.End),
            };
            segments.Add(new(start, end));
        }
        return [.. segments];

        End StopAtBoundary(int a, int b, Point2d p)
        {
            if (a < outer.Length && b < outer.Length)
            {
                var q = Metric(p);
                var first = Metric(boundaryAndSquares[a]).OffsetFrom(q);
                var second = Metric(boundaryAndSquares[b]).OffsetFrom(q);
                var nearest = double.Hypot(first.X, first.Y) <= double.Hypot(second.X, second.Y) ? a : b;
                return End.Boundary(outer[nearest]);
            }
            var square = (a - outer.Length) / 4;
            var from = (a - outer.Length) % 4;
            var to = (b - outer.Length) % 4;
            return End.On(4 * square + ((from + 1) % 4 == to ? from : to), p);
        }

        void AddSides(int[] loop, int[] supports, Point2d[] corners)
        {
            var indices = Array.ConvertAll(supports, node => Array.IndexOf(loop, node));
            for (var i = 0; i < 4; i++)
            {
                var count = ArcLength(indices, i, loop.Length);
                if (flat)
                    count = count / 2 + count % 2;
                segments.Add(new(End.Interior(corners[i]), End.Interior(corners[(i + 1) % 4]), Math.Max(1, count)));
            }
        }

        void AddSpokes(int[] supports, Point2d[] corners)
        {
            for (var i = 0; i < 4; i++)
                segments.Add(new(End.Interior(corners[i]), End.Boundary(supports[i])));
        }

        Bounds2d Box(int[] loop) => new(loop.Min(i => points[i].X), loop.Min(i => points[i].Y),
            loop.Max(i => points[i].X), loop.Max(i => points[i].Y));

        double Area(int[] loop)
        {
            var sum = 0d;
            for (var i = 0; i < loop.Length; i++)
            {
                var a = points[loop[i]];
                var b = points[loop[(i + 1) % loop.Length]];
                sum += .5 * (a.X * b.Y - b.X * a.Y);
            }
            return sum;
        }

        Point2d Metric(Point2d p) => new(p.X * scale.X, p.Y * scale.Y);
        Point2d Unmetric(Point2d p) => new(p.X / scale.X, p.Y / scale.Y);
    }

    internal static int[]? Supports(IReadOnlyList<Point2d> points, int[] loop, Bounds2d box)
    {
        if (!(box.Width > 0 && box.Height > 0))
            return null;
        Point2d[] directions = [new(-1, -1), new(1, -1), new(1, 1), new(-1, 1)];
        var selected = new int[directions.Length];
        for (var i = 0; i < directions.Length; i++)
        {
            var d = directions[i];
            var best = double.NegativeInfinity;
            foreach (var index in loop)
            {
                var p = points[index];
                var reach = d.X * (p.X - box.Min.X) / box.Width + d.Y * (p.Y - box.Min.Y) / box.Height;
                if (reach >= best)
                    (best, selected[i]) = (reach, index);
            }
        }
        return selected.Distinct().Count() == 4 ? selected : null;
    }

    private static int ArcLength(int[] indices, int side, int length)
    {
        var from = indices[side];
        var to = (side + 1) % 4;
        var forward = (indices[to] + length - from) % length;
        for (var j = 0; j < indices.Length; j++)
            if (j != side && j != to && (indices[j] + length - from) % length <= forward)
                return length - forward;
        return forward;
    }

    private static bool TooNarrow(Bounds2d inner, Bounds2d outer, double seed) =>
        Math.Min(Math.Min(inner.Min.X - outer.Min.X, inner.Min.Y - outer.Min.Y),
            Math.Min(outer.Max.X - inner.Max.X, outer.Max.Y - inner.Max.Y)) < 2 * seed;

    private static Point2d[] Corners(Bounds2d box) =>
        [box.Min, new(box.Max.X, box.Min.Y), box.Max, new(box.Min.X, box.Max.Y)];

    private static Point2d Midpoint(Point2d a, Point2d b) => new(.5 * (a.X + b.X), .5 * (a.Y + b.Y));

    private static double BoxDistance(Point2d p, Bounds2d box) =>
        double.Hypot(Math.Max(0, Math.Max(box.Min.X - p.X, p.X - box.Max.X)), Math.Max(0, Math.Max(box.Min.Y - p.Y, p.Y - box.Max.Y)));

    private static double SegmentDistance(Point2d p, Point2d a, Point2d b)
    {
        var d = b.OffsetFrom(a);
        var offset = p.OffsetFrom(a);
        var length = d.Dot(d);
        var t = length > 0 ? Math.Clamp(offset.Dot(d) / length, 0, 1) : 0;
        return double.Hypot(offset.X - t * d.X, offset.Y - t * d.Y);
    }
}
