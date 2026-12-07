// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore/src/eval/outline/pieces.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>Normalizes and compares planar pieces of a projected geometric outline.</summary>
public static partial class PlanarOutline
{
    private const double DirectionTolerance = 1e-9;

    /// <summary>Normalizes the pieces of one projected edge interval.</summary>
    /// <param name="pieces">The pieces in original order.</param>
    /// <returns>A sequence with isolated points omitted, eligible NURBS spans split into conics,
    /// and conics simplified and joined when they form lines or circles.</returns>
    public static ImmutableArray<PlanarCurvePiece> TidyStretch(ReadOnlySpan<PlanarCurvePiece> pieces) =>
        Normalize(pieces, fromEdge: true);

    /// <summary>Normalizes the conics and contiguous arcs in one silhouette.</summary>
    /// <param name="pieces">The projected silhouette pieces in order.</param>
    /// <returns>Pieces with flat conics converted to lines and circular conics converted to arcs or circles.</returns>
    public static ImmutableArray<PlanarCurvePiece> TidySilhouette(ReadOnlySpan<PlanarCurvePiece> pieces) =>
        Normalize(pieces, fromEdge: false);

    private static ImmutableArray<PlanarCurvePiece> Normalize(ReadOnlySpan<PlanarCurvePiece> pieces, bool fromEdge)
    {
        var output = new List<(PlanarCurvePiece Piece, double Sweep)>();
        foreach (var piece in pieces)
        {
            if (fromEdge && piece is PlanarCurvePiece.Point)
                continue;
            if (fromEdge && piece is PlanarCurvePiece.Spline spline && TryGetConicSpans(spline) is { } spans)
            {
                foreach (var span in spans)
                    Add(new PlanarCurvePiece.Segment(span));
            }
            else
                Add(piece);
        }
        return [.. output.Select(pair => pair is (PlanarCurvePiece.Arc arc, > Math.PI) &&
            Distance(arc.Start, arc.End) <= DirectionTolerance * (1 + Distance(arc.Center, arc.Start))
                ? (PlanarCurvePiece)new PlanarCurvePiece.Circle(arc.Center, Distance(arc.Center, arc.Start)) : pair.Piece)];

        void Add(PlanarCurvePiece piece)
        {
            var (geometry, sweep) = Simplify(piece);
            if (output.Count > 0 && output[^1] is (PlanarCurvePiece.Arc before, var covered) &&
                geometry is PlanarCurvePiece.Arc next)
            {
                var tolerance = DirectionTolerance * (1 + Distance(before.Center, before.Start));
                if (Distance(before.Center, next.Center) <= tolerance)
                {
                    if (Distance(before.End, next.Start) <= tolerance)
                    {
                        output[^1] = (before with { End = next.End }, covered + sweep);
                        return;
                    }
                    if (Distance(before.Start, next.End) <= tolerance)
                    {
                        output[^1] = (before with { Start = next.Start }, covered + sweep);
                        return;
                    }
                }
            }
            output.Add((geometry, sweep));
        }
    }

    private static ProfileConic[]? TryGetConicSpans(PlanarCurvePiece.Spline spline)
    {
        if (spline is not { Degree: 2, UsesFitPoints: false, IsPeriodic: false } ||
            spline.Controls.IsDefaultOrEmpty || spline.Weights.IsDefaultOrEmpty || spline.Knots.IsDefaultOrEmpty)
            return null;
        var points = spline.Controls;
        var knots = spline.Knots;
        var weights = spline.Weights;
        if (points.Length < 3 || (points.Length & 1) == 0 || weights.Length != points.Length ||
            knots.Length != points.Length + 3 || knots[0] != knots[1] || knots[1] != knots[2] ||
            knots[^1] != knots[^2] || knots[^2] != knots[^3])
            return null;
        for (var i = 3; i < knots.Length - 3; i += 2)
            if (knots[i] != knots[i + 1])
                return null;

        var spans = new ProfileConic[(points.Length - 1) / 2];
        for (var i = 0; i < spans.Length; i++)
        {
            var j = 2 * i;
            var w0 = weights[j];
            var w2 = weights[j + 2];
            if (!(w0 > 0 && w2 > 0))
                return null;
            var w = weights[j + 1] / Math.Sqrt(w0 * w2);
            if (!(w > 0 && double.IsFinite(w) && Shape(w) < 1 - 1e-6))
                return null;
            spans[i] = new(points[j], points[j + 1], points[j + 2], w);
        }
        return spans;
    }

    private static (PlanarCurvePiece Piece, double Sweep) Simplify(PlanarCurvePiece piece)
    {
        if (piece is PlanarCurvePiece.Arc arc)
            return (arc, Sweep(arc));
        if (piece is PlanarCurvePiece.Segment { Geometry: ProfileArc circle })
        {
            if (Math.Abs(circle.SweepRadians) >= Math.Tau)
                return (new PlanarCurvePiece.Circle(circle.Center, circle.Radius), 0);
            var span = circle.SweepRadians < 0 ? (circle.End, circle.Start) : (circle.Start, circle.End);
            return (new PlanarCurvePiece.Arc(circle.Center, span.Item1, span.Item2), Math.Abs(circle.SweepRadians));
        }
        if (piece is not PlanarCurvePiece.Segment { Geometry: ProfileConic conic })
            return (piece, 0);

        var chord = conic.End.OffsetFrom(conic.Start);
        var tangent = conic.Apex.OffsetFrom(conic.Start);
        var length = Length(chord);
        var a = Length(tangent);
        if (length > DirectionTolerance && double.IsFinite(length))
        {
            var direction = new Vector2d(chord.X / length, chord.Y / length);
            if (Math.Abs(tangent.Cross(direction)) <= 1e-7 * (1 + Math.Max(length, a)))
            {
                var (lo, hi) = (0d, 0d);
                for (var i = 0; i <= 64; i++)
                {
                    var along = EvaluateConic(conic, i / 64d).OffsetFrom(conic.Start).Dot(direction);
                    (lo, hi) = (double.MinNumber(lo, along), double.MaxNumber(hi, along));
                }
                return (Line(conic.Start.Along(direction, lo), conic.Start.Along(direction, hi)), 0);
            }
        }
        var b = Distance(conic.Apex, conic.End);
        var weight = conic.Weight;
        if (!(weight > 0 && weight < 1 && length > 0 && a > 0) ||
            Math.Abs(a - b) > DirectionTolerance * Math.Max(a, Math.Max(b, length)) ||
            Math.Abs(tangent.Dot(chord) / (a * length) - weight) > DirectionTolerance)
            return (piece, 0);
        var middle = new Point2d((conic.Start.X + conic.End.X) * .5, (conic.Start.Y + conic.End.Y) * .5);
        var center = middle.Along(middle.OffsetFrom(conic.Apex), weight * weight / (1 - weight * weight));
        var circular = tangent.Cross(chord) > 0 ? new PlanarCurvePiece.Arc(center, conic.Start, conic.End)
            : new PlanarCurvePiece.Arc(center, conic.End, conic.Start);
        return (circular, 2 * Math.Acos(weight));
    }

    private static Point2d EvaluateConic(ProfileConic conic, double t)
    {
        var shape = Shape(conic.Weight);
        var weight = shape / double.MaxNumber(1 - shape, 1e-9);
        var u = 1 - t;
        var a = u * u;
        var b = 2 * t * u * weight;
        var c = t * t;
        var sum = double.MaxNumber(a + b + c, 1e-12);
        return new((a * conic.Start.X + b * conic.Apex.X + c * conic.End.X) / sum,
            (a * conic.Start.Y + b * conic.Apex.Y + c * conic.End.Y) / sum);
    }

    private static double Shape(double weight) => weight / (1 + weight);
    private static double Length(Vector2d v) => double.Hypot(v.X, v.Y);
    private static double Distance(Point2d a, Point2d b) => Length(a.OffsetFrom(b));
    private static double Angle(Vector2d v) => Math.Atan2(v.Y, v.X);
    private static double Sweep(PlanarCurvePiece.Arc arc) => PositiveTurn(Angle(arc.End.OffsetFrom(arc.Center)) -
        Angle(arc.Start.OffsetFrom(arc.Center)));
    private static double PositiveTurn(double angle)
    {
        var turn = angle % Math.Tau;
        return turn < 0 ? turn + Math.Tau : turn;
    }
    private static PlanarCurvePiece.Segment Line(Point2d start, Point2d end) => new(new ProfileLine(start, end));
}
