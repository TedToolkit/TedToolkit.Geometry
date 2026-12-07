// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's cell_grid.rs::flatten and flatten_conic.

namespace TedToolkit.Geometry;

internal static class CellGridFlattening
{
    private const int MaximumPieces = 4096;

    internal static Point2d[] Flatten(PlanarProfileSegment segment, double tolerance) => segment switch
    {
        ProfileBezier bezier => FlattenBezier(bezier, tolerance),
        ProfileConic conic => FlattenConic(conic, tolerance),
        _ => throw new ArgumentException("A chord approximation requires a Bézier or rational quadratic."),
    };

    private static Point2d[] FlattenBezier(ProfileBezier segment, double tolerance)
    {
        var points = segment.Controls;
        var max = 0d;
        for (var i = 2; i < points.Length; i++)
        {
            var a = points[i - 2];
            var b = points[i - 1];
            var c = points[i];
            max = Math.Max(max, new Vector2d(a.X - 2 * b.X + c.X, a.Y - 2 * b.Y + c.Y).Length);
        }
        var degree = points.Length - 1;
        var pieces = Math.Ceiling(Math.Sqrt((max * degree * (degree - 1)) / (8 * tolerance)));
        if (!(pieces <= MaximumPieces))
            throw TooComplex();
        var count = Math.Max(2, (int)pieces);
        var result = new Point2d[count + 1];
        for (var i = 0; i <= count; i++)
            result[i] = segment.Evaluate((double)i / count);
        return result;
    }

    private readonly record struct ConicPiece(Point2d First, Point2d Middle, Point2d Last,
        double FirstWeight, double MiddleWeight, double LastWeight, int Depth);

    private static Point2d[] FlattenConic(ProfileConic segment, double tolerance)
    {
        var magnitude = Math.Max(Magnitude(segment.First), Math.Max(Magnitude(segment.Apex), Magnitude(segment.Last)));
        var limit = tolerance - 2 * (288 * 2.220446049250313e-16 * magnitude);
        if (!(limit > .5 * tolerance))
            throw TooComplex();
        var result = new List<Point2d> { segment.First };
        var pending = new Stack<ConicPiece>();
        pending.Push(new(segment.First, segment.Apex, segment.Last, 1, segment.Weight, 1, 0));
        var visits = 0;
        while (pending.TryPop(out var p))
        {
            if (++visits > 4 * MaximumPieces)
                throw TooComplex();
            var d = p.Last.OffsetFrom(p.First);
            var height = d.LengthSquared < 1.0020841800044864e-292
                ? Math.Min(p.Middle.DistanceTo(p.First), p.Middle.DistanceTo(p.Last))
                : CellGridPiece.ToSegment(p.Middle, p.First, p.Last);
            if (!double.IsFinite(height))
                throw TooComplex();
            if (height <= limit)
            {
                result.Add(p.Last);
                if (result.Count > MaximumPieces)
                    throw TooComplex();
                continue;
            }
            if (p.Depth >= 64)
                throw TooComplex();
            var (w0, w1, w2) = (p.FirstWeight, p.MiddleWeight, p.LastWeight);
            var leftSum = w0 + w1;
            var midSum = w0 + 2 * w1 + w2;
            var rightSum = w1 + w2;
            var q = new Point2d(p.First.X * (w0 / leftSum) + p.Middle.X * (w1 / leftSum),
                p.First.Y * (w0 / leftSum) + p.Middle.Y * (w1 / leftSum));
            var m = new Point2d(p.First.X * (w0 / midSum) + p.Middle.X * (2 * w1 / midSum) + p.Last.X * (w2 / midSum),
                p.First.Y * (w0 / midSum) + p.Middle.Y * (2 * w1 / midSum) + p.Last.Y * (w2 / midSum));
            var r = new Point2d(p.Middle.X * (w1 / rightSum) + p.Last.X * (w2 / rightSum),
                p.Middle.Y * (w1 / rightSum) + p.Last.Y * (w2 / rightSum));
            pending.Push(new(m, r, p.Last, midSum / 4, rightSum / 2, w2, p.Depth + 1));
            pending.Push(new(p.First, q, m, w0, leftSum / 2, midSum / 4, p.Depth + 1));
        }
        return result.ToArray();

        static double Magnitude(Point2d p) => Math.Max(Math.Abs(p.X), Math.Abs(p.Y));
    }

    private static ArgumentException TooComplex() => new("A field curve cannot be followed within the admitted chord tolerance and work limit.");
}
