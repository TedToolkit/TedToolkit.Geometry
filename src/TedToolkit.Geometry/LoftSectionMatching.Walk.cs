// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the cyclic grid search in solidcore/src/sweep/loft_sections.rs.

namespace TedToolkit.Geometry;

public static partial class LoftSectionMatching
{
    private const int LoftGridCells = 4_000_000;
    private const double LoftMinimumEdge = 1e-5;

    private readonly record struct LoftPairFrame(Point2d Center, double Scale, Vector2d X, Vector2d Y)
    {
        internal Vector2d Direction(Vector2d d) => new(X.Dot(d), Y.Dot(d));

        internal Vector2d Point(Point2d p)
        {
            var position = Direction(p.OffsetFrom(Center));
            return position * (1 / Scale);
        }

        internal Point2d Local(Vector2d p) => Center.Along(X * p.X + Y * p.Y, Scale);
    }

    private static Vector3d CarryLoftAxis(Vector3d axis, Vector3d from, Vector3d to)
    {
        var pole = from.Cross(to);
        if (pole.TryGetLengthAndDirection(out var sine, out var unit) && sine > 1e-12)
        {
            var cosine = from.Dot(to);
            axis = axis.Scale(cosine).Add(unit.Cross(axis).Scale(sine)).Add(unit.Scale(unit.Dot(axis) * (1 - cosine)));
        }
        if (axis.Subtract(to.Scale(to.Dot(axis))).TryNormalizeDirection(out var result))
            return result;
        var other = Math.Abs(to.X) < .9 ? new Vector3d(1, 0, 0) : new Vector3d(0, 1, 0);
        return to.Cross(other).TryNormalizeDirection(out result) ? result : new(1, 0, 0);
    }

    private sealed class LoftSide
    {
        internal LoftSide(LoftTracePiece[] pieces, LoftPairFrame frame)
        {
            Frame = frame;
            Segments = Array.ConvertAll(pieces, piece => new LoftMeasuredSegment(piece.Segment, piece.Length));
            Points = Array.ConvertAll(Segments, segment => frame.Point(segment.Geometry.Start));
            Features = Array.ConvertAll(pieces, piece => piece.IsFeature);
            Previous = new Vector2d[Segments.Length];
            Next = new Vector2d[Segments.Length];
            for (var i = 0; i < Segments.Length; i++)
            {
                Previous[i] = frame.Direction(Segments[(i + Segments.Length - 1) % Segments.Length].Tangent(atEnd: true));
                Next[i] = frame.Direction(Segments[i].Tangent(atEnd: false));
            }
            if (!Points.All(p => double.IsFinite(p.X) && double.IsFinite(p.Y)) || !double.IsFinite(Segments.Sum(s => s.Length)))
                throw new ArgumentException("The loft section exceeds the finite matching range.");
        }

        internal LoftPairFrame Frame { get; }
        internal LoftMeasuredSegment[] Segments { get; }
        internal Vector2d[] Points { get; }
        internal bool[] Features { get; }
        internal Vector2d[] Previous { get; }
        internal Vector2d[] Next { get; }
        internal int Count => Segments.Length;

        internal (double Parameter, Vector2d Point, Vector2d Tangent) Land(int edge, Vector2d point)
        {
            var segment = Segments[edge];
            var t = segment.Nearest(Frame.Local(point));
            var (position, derivative) = segment.Sample(t);
            var tangent = UnitLoftVector(derivative) ?? segment.Tangent(atEnd: t >= .5);
            return (t, Frame.Point(position), Frame.Direction(tangent));
        }
    }

    private sealed record LoftGrid(LoftSide A, LoftSide B)
    {
        internal double Pair(int i, int j) => A.Features[i] && B.Features[j]
            ? (A.Points[i] - B.Points[j]).Length + .5 * (LoftTurn(A.Previous[i], B.Previous[j]) + LoftTurn(A.Next[i], B.Next[j]))
            : double.PositiveInfinity;

        internal static double Alone(LoftSide source, int i, LoftSide target, int edge)
        {
            var point = source.Points[i];
            var land = target.Land(edge, point);
            return (point - land.Point).Length + .5 * (LoftTurn(source.Previous[i], land.Tangent) +
                LoftTurn(source.Next[i], land.Tangent)) + .1;
        }
    }

    private static double LoftTurn(Vector2d a, Vector2d b) => 1 - a.Dot(b);

    private static Vector2d? UnitLoftVector(Vector2d d)
    {
        var length = d.Length;
        return length > 0 && double.IsFinite(length) ? d * (1 / length) : null;
    }

    private enum LoftStep : byte { Pair, OnlyA, OnlyB, Start }

    private sealed record LoftWalk(int Start, double Cost, List<LoftStep> Steps)
    {
        internal (int[] Low, int[] High) Bounds(int m)
        {
            var low = new int[m + 1];
            Array.Fill(low, int.MaxValue);
            var high = new int[m + 1];
            var (i, j) = (0, Start);
            Visit();
            foreach (var step in Steps)
            {
                if (step != LoftStep.OnlyB)
                    i++;
                if (step != LoftStep.OnlyA)
                    j++;
                Visit();
            }
            return (low, high);

            void Visit()
            {
                low[i] = Math.Min(low[i], j);
                high[i] = Math.Max(high[i], j);
            }
        }
    }

    private static LoftWalk BestLoftWalk(LoftGrid grid, CancellationToken cancellationToken)
    {
        int m = grid.A.Count, n = grid.B.Count;
        var room = new int[m + 1];
        Array.Fill(room, n);
        var best = WalkLoftGrid(grid, 0, new int[m + 1], room, cancellationToken);
        var (left, right) = best.Bounds(m);
        Search(0, left, n, Array.ConvertAll(right, column => column + n), 0);
        return best;

        // Optimal paths from adjacent starts can be chosen without crossing.
        void Search(int first, int[] low, int last, int[] high, int depth)
        {
            if (last - first <= 1)
                return;
            if (depth > 64)
                throw new ArithmeticException("The loft correspondence search exceeded its depth.");
            var start = first + (last - first) / 2;
            var walk = WalkLoftGrid(grid, start, low, high, cancellationToken);
            var band = 1e-12 * Math.Max(1, Math.Abs(best.Cost));
            if (walk.Cost < best.Cost - band || walk.Cost <= best.Cost + band && walk.Start < best.Start)
                best = walk;
            var (l, h) = walk.Bounds(m);
            Search(first, low, start, h, depth + 1);
            Search(start, l, last, high, depth + 1);
        }
    }

    private static LoftWalk WalkLoftGrid(LoftGrid grid, int start, int[] low, int[] high, CancellationToken cancellationToken)
    {
        int m = grid.A.Count, n = grid.B.Count;
        var end = start + n;
        var rows = new (int Low, int High, int Offset)[m + 1];
        var count = 0;
        for (var i = 0; i <= m; i++)
        {
            var rowLow = Math.Max(low[i], start);
            var rowHigh = Math.Min(high[i], end);
            rows[i] = (rowLow, rowHigh, count);
            count = checked(count + Math.Max(0, rowHigh - rowLow + 1));
        }
        var moves = new LoftStep[count];
        double[] previous = [];
        for (var i = 0; i <= m; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var (left, right, offset) = rows[i];
            var here = new double[Math.Max(0, right - left + 1)];
            var prior = i == 0 ? (1, 0, 0) : rows[i - 1];
            for (var j = left; j <= right; j++)
            {
                var best = i == 0 && j == start ? 0 : double.PositiveInfinity;
                var step = LoftStep.Start;
                if (i > 0)
                {
                    if (j > 0 && j - 1 >= prior.Item1 && j - 1 <= prior.Item2)
                        TryStep(previous[j - 1 - prior.Item1] + grid.Pair(i - 1, (j - 1) % n), LoftStep.Pair);
                    if (j >= prior.Item1 && j <= prior.Item2)
                        TryStep(previous[j - prior.Item1] + LoftGrid.Alone(grid.A, i - 1, grid.B, (j + n - 1) % n), LoftStep.OnlyA);
                }
                if (j > left)
                    TryStep(here[j - left - 1] + LoftGrid.Alone(grid.B, (j - 1) % n, grid.A, (i + m - 1) % m), LoftStep.OnlyB);
                here[j - left] = best;
                moves[offset + j - left] = step;

                void TryStep(double cost, LoftStep move)
                {
                    if (cost < best)
                        (best, step) = (cost, move);
                }
            }
            previous = here;
        }
        var last = rows[m];
        if (end < last.Low || end > last.High || !double.IsFinite(previous[end - last.Low]))
            throw NoLoftCorrespondence();
        var steps = new List<LoftStep>();
        var (row, column) = (m, end);
        while (row != 0 || column != start)
        {
            var current = rows[row];
            var step = moves[current.Offset + column - current.Low];
            if (step == LoftStep.Start)
                throw NoLoftCorrespondence();
            steps.Add(step);
            if (step != LoftStep.OnlyB)
                row--;
            if (step != LoftStep.OnlyA)
                column--;
        }
        steps.Reverse();
        return new(start, previous[end - last.Low], steps);
    }

    private static ArithmeticException NoLoftCorrespondence() => new("The loft sections have no representable ordered correspondence.");
}
