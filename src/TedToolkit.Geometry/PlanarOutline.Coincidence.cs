using System.Collections.Immutable;

namespace TedToolkit.Geometry;

public static partial class PlanarOutline
{
    /// <summary>Tests a point against the line, circle, arc, conic or ellipse of a projected piece.</summary>
    /// <param name="piece">The projected piece to test.</param>
    /// <param name="point">The point in outline coordinates.</param>
    /// <param name="tolerance">The finite nonnegative distance in outline units.</param>
    /// <returns>Whether the point is near the piece. Isolated points and generic splines return false.</returns>
    /// <remarks>Lines and circular pieces use analytic distance checks. Conics and ellipses use
    /// sampled chords with an allowance of one hundred-thousandth of the piece size.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is negative or nonfinite.</exception>
    public static bool IsNear(PlanarCurvePiece piece, Point2d point, double tolerance)
    {
        ValidateDistance(tolerance, nameof(tolerance));
        return Near(NormalizeArcRepresentation(piece));

        bool Near(PlanarCurvePiece geometry) => geometry switch
        {
            PlanarCurvePiece.Segment { Geometry: ProfileLine line } => DistanceToSegment(line.Start, line.End) <= tolerance,
            PlanarCurvePiece.Circle circle => Math.Abs(Distance(point, circle.Center) - circle.Radius) <= tolerance,
            PlanarCurvePiece.Arc arc => Math.Abs(Distance(point, arc.Center) - Distance(arc.Start, arc.Center)) <= tolerance &&
                PositiveTurn(Angle(point.OffsetFrom(arc.Center)) - Angle(arc.Start.OffsetFrom(arc.Center))) <= Sweep(arc) ||
                Distance(point, arc.Start) <= tolerance || Distance(point, arc.End) <= tolerance,
            PlanarCurvePiece.Segment { Geometry: ProfileConic conic } => ChordHit(t => EvaluateConic(conic, t), 256,
                1e-5 * Math.Max(Distance(conic.Start, conic.End), Distance(conic.Start, conic.Apex))),
            PlanarCurvePiece.Ellipse ellipse => ChordHit(t => EvaluateEllipse(ellipse, Math.Tau * t), 1024,
                1e-5 * Distance(ellipse.Center, ellipse.MajorEnd)),
            _ => false,
        };

        double DistanceToSegment(Point2d a, Point2d b)
        {
            var ab = b.OffsetFrom(a);
            var len = Length(ab);
            if (!(len > 0 && double.IsFinite(len)))
                return Distance(point, a);
            var axis = new Vector2d(ab.X / len, ab.Y / len);
            var along = Math.Clamp(point.OffsetFrom(a).Dot(axis), 0, len);
            return Distance(point, a.Along(axis, along));
        }

        bool ChordHit(Func<double, Point2d> evaluate, int count, double slack)
        {
            var a = evaluate(0);
            for (var i = 1; i <= count; i++)
            {
                var b = evaluate(i / (double)count);
                if (DistanceToSegment(a, b) <= tolerance + slack)
                    return true;
                a = b;
            }
            return false;
        }
    }

    /// <summary>Evaluates the ellipse at the supplied angle in radians.</summary>
    /// <param name="ellipse">The projected ellipse.</param>
    /// <param name="angleRadians">The angle measured from its major-axis endpoint.</param>
    /// <returns>The point on the ellipse in outline coordinates.</returns>
    public static Point2d EvaluateEllipse(PlanarCurvePiece.Ellipse ellipse, double angleRadians)
    {
        ArgumentNullException.ThrowIfNull(ellipse);
        var major = ellipse.MajorEnd.OffsetFrom(ellipse.Center);
        var length = double.MaxNumber(Length(major), 1e-12);
        var minor = new Vector2d(-major.Y / length * ellipse.MinorRadius, major.X / length * ellipse.MinorRadius);
        var (sin, cos) = Math.SinCos(angleRadians);
        return ellipse.Center.Along(major, cos).Along(minor, sin);
    }

    /// <summary>Moves each open endpoint to the first earlier endpoint within the given gap.</summary>
    /// <param name="pieces">The pieces in order of precedence.</param>
    /// <param name="gap">The finite nonnegative snapping distance.</param>
    /// <returns>The pieces in the same order with open endpoints joined.</returns>
    /// <remarks>Lines, arcs, conics and open splines participate. Closed pieces retain their definitions.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The gap is negative or nonfinite.</exception>
    public static ImmutableArray<PlanarCurvePiece> SnapSharedEndpoints(ReadOnlySpan<PlanarCurvePiece> pieces, double gap)
    {
        ValidateDistance(gap, nameof(gap));
        var seen = new List<Point2d>();
        var output = ImmutableArray.CreateBuilder<PlanarCurvePiece>(pieces.Length);
        foreach (var source in pieces)
        {
            var piece = NormalizeArcRepresentation(source);
            output.Add(piece switch
            {
                PlanarCurvePiece.Segment { Geometry: ProfileLine line } => Line(Snap(line.Start), Snap(line.End)),
                PlanarCurvePiece.Arc arc => arc with { Start = Snap(arc.Start), End = Snap(arc.End) },
                PlanarCurvePiece.Segment { Geometry: ProfileConic conic } =>
                    new PlanarCurvePiece.Segment(conic with { First = Snap(conic.Start), Last = Snap(conic.End) }),
                PlanarCurvePiece.Spline { IsPeriodic: false } spline when !spline.Controls.IsDefaultOrEmpty => SnapSpline(spline),
                _ => piece,
            });
        }
        return output.MoveToImmutable();

        Point2d Snap(Point2d point)
        {
            foreach (var previous in seen)
                if (Distance(previous, point) <= gap)
                    return previous;
            seen.Add(point);
            return point;
        }

        PlanarCurvePiece.Spline SnapSpline(PlanarCurvePiece.Spline spline)
        {
            var start = Snap(spline.Controls[0]);
            var end = spline.Controls.Length > 1 ? Snap(spline.Controls[^1]) : start;
            return start == spline.Controls[0] && end == spline.Controls[^1] ? spline :
                spline with { Controls = spline.Controls.SetItem(0, start).SetItem(spline.Controls.Length - 1, end) };
        }
    }

    /// <summary>Merges overlapping collinear intervals and removes duplicate nonline pieces.</summary>
    /// <param name="pieces">The outline pieces in their original order.</param>
    /// <param name="tolerance">The finite nonnegative coincidence distance.</param>
    /// <returns>The merged lines first, followed by the first occurrence of each retained piece.</returns>
    /// <remarks>Each collinear group follows the direction of its first nondegenerate line.
    /// Only splines with the same degree, representation and knot and weight data can match.
    /// A spline with implicit uniform parameters can also match in reverse point order.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is negative or nonfinite.</exception>
    public static ImmutableArray<PlanarCurvePiece> MergeCoincident(ReadOnlySpan<PlanarCurvePiece> pieces, double tolerance)
    {
        ValidateDistance(tolerance, nameof(tolerance));
        var lines = new List<ProfileLine>();
        var others = new List<PlanarCurvePiece>();
        foreach (var source in pieces)
        {
            var piece = NormalizeArcRepresentation(source);
            if (piece is PlanarCurvePiece.Segment { Geometry: ProfileLine line })
                lines.Add(line);
            else if (!others.Any(prior => Matches(prior, piece, tolerance)))
                others.Add(piece);
        }

        var used = new bool[lines.Count];
        var intervals = new List<(double Min, double Max)>();
        var result = ImmutableArray.CreateBuilder<PlanarCurvePiece>();
        for (var i = 0; i < lines.Count; i++)
        {
            if (used[i])
                continue;
            var a = lines[i].Start;
            var direction = lines[i].End.OffsetFrom(a);
            var length = Length(direction);
            if (!(length > DirectionTolerance && double.IsFinite(length)))
                continue;
            direction = new(direction.X / length, direction.Y / length);
            intervals.Clear();
            for (var j = i; j < lines.Count; j++)
            {
                if (used[j])
                    continue;
                var first = lines[j].Start.OffsetFrom(a);
                var last = lines[j].End.OffsetFrom(a);
                if (!(Math.Abs(first.Cross(direction)) <= tolerance && Math.Abs(last.Cross(direction)) <= tolerance))
                    continue;
                used[j] = true;
                var u = first.Dot(direction);
                var v = last.Dot(direction);
                intervals.Add((Math.Min(u, v), Math.Max(u, v)));
            }
            if (intervals.Count == 0)
                continue;
            intervals.Sort(static (x, y) => x.Min.CompareTo(y.Min));
            var (lo, hi) = intervals[0];
            for (var j = 1; j < intervals.Count; j++)
            {
                var (from, to) = intervals[j];
                if (from <= hi + tolerance)
                    hi = Math.Max(hi, to);
                else
                {
                    result.Add(Line(a.Along(direction, lo), a.Along(direction, hi)));
                    (lo, hi) = (from, to);
                }
            }
            result.Add(Line(a.Along(direction, lo), a.Along(direction, hi)));
        }
        result.AddRange(others);
        return result.ToImmutable();
    }

    private static bool Matches(PlanarCurvePiece first, PlanarCurvePiece second, double tolerance)
    {
        return (first, second) switch
        {
            (PlanarCurvePiece.Circle a, PlanarCurvePiece.Circle b) => Same(a.Center, b.Center) &&
                Math.Abs(a.Radius - b.Radius) <= tolerance,
            (PlanarCurvePiece.Arc a, PlanarCurvePiece.Arc b) => Same(a.Center, b.Center) && Same(a.Start, b.Start) &&
                Same(a.End, b.End) && Math.Abs(Sweep(a) - Sweep(b)) < Math.PI,
            (PlanarCurvePiece.Segment { Geometry: ProfileConic a }, PlanarCurvePiece.Segment { Geometry: ProfileConic b }) =>
                Same(a.Apex, b.Apex) && Math.Abs(Shape(a.Weight) - Shape(b.Weight)) <= DirectionTolerance &&
                (Same(a.Start, b.Start) && Same(a.End, b.End) || Same(a.Start, b.End) && Same(a.End, b.Start)),
            (PlanarCurvePiece.Ellipse a, PlanarCurvePiece.Ellipse b) => Same(a.Center, b.Center) &&
                Math.Abs(a.MinorRadius - b.MinorRadius) <= tolerance &&
                (Same(a.MajorEnd, b.MajorEnd) || Same(a.MajorEnd, b.Center.Along(b.Center.OffsetFrom(b.MajorEnd), 1))),
            (PlanarCurvePiece.Spline a, PlanarCurvePiece.Spline b) => a.Controls.AsSpan().Length == b.Controls.AsSpan().Length &&
                a.Degree == b.Degree && a.UsesFitPoints == b.UsesFitPoints && a.IsPeriodic == b.IsPeriodic &&
                a.Knots.AsSpan().SequenceEqual(b.Knots.AsSpan()) && a.Weights.AsSpan().SequenceEqual(b.Weights.AsSpan()) &&
                (SamePoints(a.Controls, b.Controls, false) ||
                    a.Knots.IsDefaultOrEmpty && a.Weights.IsDefaultOrEmpty && SamePoints(a.Controls, b.Controls, true)),
            _ => false,
        };

        bool Same(Point2d a, Point2d b) => Distance(a, b) <= tolerance;

        bool SamePoints(ImmutableArray<Point2d> a, ImmutableArray<Point2d> b, bool reverse)
        {
            var aa = a.AsSpan();
            var bb = b.AsSpan();
            for (var i = 0; i < aa.Length; i++)
                if (!Same(aa[i], bb[reverse ? aa.Length - 1 - i : i]))
                    return false;
            return true;
        }
    }

    private static PlanarCurvePiece NormalizeArcRepresentation(PlanarCurvePiece piece) =>
        piece is PlanarCurvePiece.Segment { Geometry: ProfileArc } ? Simplify(piece).Piece : piece;

    private static void ValidateDistance(double distance, string argument)
    {
        if (!(distance >= 0 && double.IsFinite(distance)))
            throw new ArgumentOutOfRangeException(argument);
    }
}
