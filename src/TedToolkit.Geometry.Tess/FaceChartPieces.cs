// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-tess/src/mesher/pieces.rs.

namespace TedToolkit.Geometry.Tess;

internal static class FaceChartPieces
{
    internal static Layout? Cut(IReadOnlyList<Point2d> boundary, int[][] loops, Segment[] segments, Vector2d scale,
        Func<Point2d, Point2d, double, double, double[]> seeds, int maximumPoints = StructuredFaceGrid.MaximumGridPoints)
    {
        if (segments.Length == 0 || maximumPoints < 0 || !(scale.X > 0 && scale.Y > 0 && double.IsFinite(scale.X) && double.IsFinite(scale.Y)))
            return null;
        var chartOrigin = boundary.Count > 0 ? boundary[0] : default;
        var cutPoints = new List<Point2d>();
        var nodes = new Dictionary<(long X, long Y), int>();
        var ends = new (int A, int B)[segments.Length];
        var along = Array.ConvertAll(segments, _ => new List<int>());
        for (var i = 0; i < segments.Length; i++)
        {
            var a = Node(segments[i].Start);
            var b = Node(segments[i].End);
            if (a < 0 || b < 0)
                return null;
            ends[i] = (a, b);
        }

        var spacing = new double[boundary.Count];
        Array.Fill(spacing, double.PositiveInfinity);
        var boundarySides = new HashSet<PlanarTriangulation.Side>();
        var half = new List<(int A, int B)>();
        foreach (var loop in loops)
        {
            if (loop.Length < 3)
                return null;
            var longest = 0d;
            var anchor = (A: 0, B: 0);
            for (var i = 0; i < loop.Length; i++)
            {
                var a = loop[i];
                var b = loop[(i + 1) % loop.Length];
                var gap = Distance(At(a), At(b));
                spacing[a] = .5 * (gap + Distance(At(a), At(loop[(i + loop.Length - 1) % loop.Length])));
                boundarySides.Add(PlanarTriangulation.Side.Of(a, b));
                if (gap >= longest)
                    (longest, anchor) = (gap, (a, b));
            }
            if (!(longest > 0))
                return null;
            var p = Metric(At(anchor.A));
            var q = Metric(At(anchor.B));
            var left = new Point2d(.5 * (p.X + q.X) - 1e-4 * (q.Y - p.Y), .5 * (p.Y + q.Y) + 1e-4 * (q.X - p.X));
            var forward = false;
            foreach (var test in loops)
                if (Contains(test, left))
                    forward = !forward;
            for (var i = 0; i < loop.Length; i++)
            {
                var a = loop[i];
                var b = loop[(i + 1) % loop.Length];
                if (a != b)
                    half.Add(forward ? (a, b) : (b, a));
            }
        }

        var boundaryHalf = half.Count;
        for (var i = 0; i < ends.Length; i++)
        {
            var (start, end) = ends[i];
            if (start == end)
                continue;
            var origin = At(start);
            along[i].Insert(0, start);
            along[i].Add(end);
            var ordered = along[i].OrderBy(k => Distance(origin, At(k))).ToArray();
            var total = Distance(origin, At(end));
            for (var j = 1; j < ordered.Length; j++)
            {
                var a = ordered[j - 1];
                var b = ordered[j];
                if (a == b || !boundarySides.Add(PlanarTriangulation.Side.Of(a, b)))
                    continue;
                var p = At(a);
                var q = At(b);
                var previous = a;
                var fractions = segments[i].Count is { } count && total > 0
                    ? EvenSamples(count * (Distance(p, q) / total))
                    : seeds(p, q, Spacing(a), Spacing(b));
                foreach (var f in fractions.Take(4096))
                {
                    if (!(f > 0 && f < 1) || cutPoints.Count >= maximumPoints)
                        return null;
                    var next = boundary.Count + cutPoints.Count;
                    cutPoints.Add(p.Along(q.OffsetFrom(p), f));
                    AddCut(previous, next);
                    previous = next;
                }
                AddCut(previous, b);
            }
        }
        if (half.Count == boundaryHalf)
            return null;
        if (ExtractRings(half, k => Metric(At(k))) is not { } rings)
            return null;
        var outside = new List<(int[] Ring, double Area, List<int[]> Holes)>();
        var holes = new List<int[]>();
        foreach (var ring in rings)
        {
            var first = Metric(At(ring[0]));
            var previous = default(Vector2d);
            var twiceArea = 0d;
            for (var i = 1; i < ring.Length; i++)
            {
                var next = Metric(At(ring[i])).OffsetFrom(first);
                twiceArea += PlanarSegment.Cross(previous, next);
                previous = next;
            }
            if (twiceArea > 0)
                outside.Add((ring, .5 * twiceArea, []));
            else
                holes.Add(ring);
        }
        foreach (var hole in holes)
        {
            var p = Metric(At(hole[0]));
            var host = -1;
            for (var i = 0; i < outside.Count; i++)
                if ((host < 0 || outside[i].Area < outside[host].Area) && Contains(outside[i].Ring, p))
                    host = i;
            if (host < 0)
                return null;
            outside[host].Holes.Add(hole);
        }
        return outside.Count == 0 ? null : new([.. cutPoints], [.. outside.Select(p => new Piece(p.Ring, [.. p.Holes]))]);

        int Node(End end)
        {
            if (end.Kind == EndKind.Boundary)
                return (uint)end.Index < (uint)boundary.Count ? end.Index : -1;
            if (!end.Location.IsFinite || end.Kind == EndKind.OnCut && (uint)end.Index >= (uint)segments.Length)
                return -1;
            var bits = (BitConverter.DoubleToInt64Bits(end.Location.X), BitConverter.DoubleToInt64Bits(end.Location.Y));
            if (!nodes.TryGetValue(bits, out var index))
            {
                if (cutPoints.Count >= maximumPoints)
                    return -1;
                index = boundary.Count + cutPoints.Count;
                cutPoints.Add(end.Location);
                nodes.Add(bits, index);
            }
            if (end.Kind == EndKind.OnCut)
                along[end.Index].Add(index);
            return index;
        }

        Point2d At(int index) => index < boundary.Count ? boundary[index] : cutPoints[index - boundary.Count];
        Point2d Metric(Point2d point) => new((point.X - chartOrigin.X) * scale.X, (point.Y - chartOrigin.Y) * scale.Y);
        double Distance(Point2d a, Point2d b) => double.Hypot((a.X - b.X) * scale.X, (a.Y - b.Y) * scale.Y);
        double Spacing(int index) => index < boundary.Count ? spacing[index] : double.PositiveInfinity;

        bool Contains(int[] ring, Point2d p)
        {
            var inside = false;
            for (var i = 0; i < ring.Length; i++)
            {
                var a = Metric(At(ring[i]));
                var b = Metric(At(ring[(i + 1) % ring.Length]));
                if ((a.Y > p.Y) != (b.Y > p.Y) && p.X < a.X + (p.Y - a.Y) / (b.Y - a.Y) * (b.X - a.X))
                    inside = !inside;
            }
            return inside;
        }

        void AddCut(int a, int b)
        {
            half.Add((a, b));
            half.Add((b, a));
        }
    }

    private static double[] EvenSamples(double requested)
    {
        var count = (int)Math.Clamp(Math.Round(requested, MidpointRounding.AwayFromZero), 1, 4096);
        return Enumerable.Range(1, count - 1).Select(i => (double)i / count).ToArray();
    }

    private static List<int[]>? ExtractRings(List<(int A, int B)> half, Func<int, Point2d> position)
    {
        var outgoing = Enumerable.Range(0, half.Count).ToLookup(i => half[i].A,
            i => (Angle: Angle(half[i].A, half[i].B), Edge: i));
        var ordered = outgoing.ToDictionary(group => group.Key, group => group.OrderBy(edge => edge.Angle).ToArray());
        var used = new bool[half.Count];
        var rings = new List<int[]>();
        for (var start = 0; start < half.Count; start++)
        {
            if (used[start])
                continue;
            var edge = start;
            var ring = new List<int>();
            do
            {
                if (used[edge])
                    return null;
                used[edge] = true;
                ring.Add(half[edge].A);
                edge = Next(edge);
                if (edge < 0)
                    return null;
            } while (edge != start);
            rings.Add([.. ring]);
        }
        return rings;

        int Next(int edge)
        {
            var (a, b) = half[edge];
            if (!ordered.TryGetValue(b, out var list))
                return -1;
            var back = Angle(b, a) - 1e-12;
            var wrap = -1;
            var reverse = -1;
            // Keep the face to the left by choosing the first clockwise edge from the reversal.
            for (var i = list.Length - 1; i >= 0; i--)
            {
                var candidate = list[i];
                if (half[candidate.Edge].B == a)
                {
                    reverse = candidate.Edge;
                    continue;
                }
                if (candidate.Angle < back)
                    return candidate.Edge;
                if (wrap < 0)
                    wrap = candidate.Edge;
            }
            return wrap >= 0 ? wrap : reverse;
        }

        double Angle(int a, int b)
        {
            var d = position(b).OffsetFrom(position(a));
            return Math.Atan2(d.Y, d.X);
        }
    }

    internal enum EndKind { Boundary, Interior, OnCut }
    internal readonly record struct End(EndKind Kind, int Index, Point2d Location)
    {
        internal static End Boundary(int index) => new(EndKind.Boundary, index, default);
        internal static End Interior(Point2d point) => new(EndKind.Interior, -1, point);
        internal static End On(int cut, Point2d point) => new(EndKind.OnCut, cut, point);
    }
    internal readonly record struct Segment(End Start, End End, int? Count = null);
    internal sealed record Piece(int[] Ring, int[][] Holes);
    internal sealed record Layout(Point2d[] CutPoints, Piece[] Pieces);
}
