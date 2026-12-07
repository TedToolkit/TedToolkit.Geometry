// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts natural_spans, cyclic_beziers, fit_splines, and compact_fit in SolidCore's curve/fit_projection.rs.

namespace TedToolkit.Geometry;

/// <summary>Selects the end conditions of a planar cubic interpolation.</summary>
public enum PlanarFitMode
{
    /// <summary>Sets the second derivative to zero at both ends.</summary>
    Natural,

    /// <summary>Matches position, first derivative, and second derivative across the exact closing sample.</summary>
    Periodic,
}

/// <summary>The four defining points of one interpolating cubic Bézier span.</summary>
/// <param name="Start">The first interpolation point.</param>
/// <param name="FirstControl">The first interior control.</param>
/// <param name="SecondControl">The second interior control.</param>
/// <param name="End">The second interpolation point.</param>
/// <param name="ChordWidth">The width of this span in the source chord-length parameterization.</param>
public readonly record struct PlanarFitSpan(Point2d Start, Point2d FirstControl, Point2d SecondControl, Point2d End, double ChordWidth);

/// <summary>Builds exact control-spline forms of planar natural and periodic cubic interpolations.</summary>
public static class PlanarSplineFits
{
    private const int MaximumFitControls = 16_384;
    private const double MinimumChord = 1e-9;
    private const double MaximumPeriodicCoordinate = 1e9;
    private const double Roundoff = 2.220446049250313e-16;

    /// <summary>Interpolates the points by cubic Bézier spans with chord-length parameter widths.</summary>
    /// <param name="points">Two or more finite ordered interpolation points. Periodic interpolation requires at least three distinct points and an exact closing sample.</param>
    /// <param name="mode">The natural or periodic end conditions.</param>
    /// <returns>The spans in source order, one for each pair of adjacent samples.</returns>
    /// <remarks>Natural interpolation gives a coincident or very short chord the minimum width of 1e-9. Periodic interpolation requires every chord to exceed that width.</remarks>
    /// <exception cref="ArgumentException">The sample list is invalid for the selected mode.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The mode is invalid.</exception>
    /// <exception cref="ArithmeticException">The interpolation cannot be represented with finite controls.</exception>
    public static PlanarFitSpan[] FitBezierSpans(ReadOnlySpan<Point2d> points, PlanarFitMode mode = PlanarFitMode.Natural)
    {
        if (mode is not (PlanarFitMode.Natural or PlanarFitMode.Periodic))
            throw new ArgumentOutOfRangeException(nameof(mode));
        if (points.Length is < 2 or > MaximumFitControls)
            throw new ArgumentException("Fit splines require between two and 16384 interpolation points.", nameof(points));
        foreach (var point in points)
            if (!IsFinite(point))
                throw new ArgumentException("Interpolation points must be finite.", nameof(points));

        var h = new double[points.Length - 1];
        for (var i = 0; i < h.Length; i++)
        {
            var distance = points[i].DistanceTo(points[i + 1]);
            if (!double.IsFinite(distance))
                throw new ArgumentException("Interpolation chords must have finite length.", nameof(points));
            h[i] = Math.Max(distance, MinimumChord);
        }

        var periodic = mode == PlanarFitMode.Periodic;
        if (!periodic && points.Length == 2)
        {
            var chord = points[1].OffsetFrom(points[0]);
            return [new(points[0], points[0].Along(chord, 1d / 3), points[1].Along(chord, -1d / 3), points[1], h[0])];
        }
        var moments = new Vector2d[points.Length];
        if (periodic)
        {
            CheckPeriodic(points, h);
            SolvePeriodic(points, h, moments);
        }
        else
        {
            SolveNatural(points, h, moments);
        }

        var spans = new PlanarFitSpan[h.Length];
        for (var i = 0; i < spans.Length; i++)
        {
            var width = h[i];
            var a = points[i];
            var b = points[i + 1];
            var chord = b.OffsetFrom(a);
            var left = 2 * moments[i] + moments[i + 1];
            var right = moments[i] + 2 * moments[i + 1];
            var firstTangent = periodic ? chord - left * (width * width / 6) : (Divide(chord, width) - left * (width / 6)) * width;
            var lastTangent = periodic ? chord + right * (width * width / 6) : (Divide(chord, width) + right * (width / 6)) * width;
            var first = a.Along(firstTangent, 1d / 3);
            var second = b.Along(lastTangent, -1d / 3);
            if (!(periodic ? IsPeriodicPoint(first) && IsPeriodicPoint(second) : IsFinite(first) && IsFinite(second)))
                throw new ArithmeticException("A fitted cubic control exceeds the supported coordinate range.");
            spans[i] = new(a, first, second, b, width);
        }
        return spans;
    }

    /// <summary>Fits clamped cubic splines within the requested control budget.</summary>
    /// <param name="points">The ordered interpolation points, including the closing point for a periodic fit.</param>
    /// <param name="maximumControls">The maximum controls per piece, from four through 16384.</param>
    /// <param name="mode">The natural or periodic end conditions.</param>
    /// <returns>Exact pieces in source order. Each piece has a local parameter domain starting at zero.</returns>
    /// <remarks>Compact pieces use chord knots when their Bézier controls can be reconstructed within roundoff. Other pieces retain the defining Bézier spans on consecutive unit intervals.</remarks>
    /// <exception cref="ArgumentException">The samples are invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The control budget or mode is invalid.</exception>
    /// <exception cref="ArithmeticException">The interpolation cannot be represented with finite controls.</exception>
    public static BSplineCurve2d[] FitControlSplines(ReadOnlySpan<Point2d> points, int maximumControls,
        PlanarFitMode mode = PlanarFitMode.Natural)
    {
        if (maximumControls is < 4 or > MaximumFitControls)
            throw new ArgumentOutOfRangeException(nameof(maximumControls));
        var spans = FitBezierSpans(points, mode);
        var pieces = new List<BSplineCurve2d>();
        var compactLimit = maximumControls - 3;
        for (var first = 0; first < spans.Length; first += compactLimit)
        {
            var chunk = spans.AsSpan(first, Math.Min(compactLimit, spans.Length - first));
            if (TryCompact(chunk) is { } compact)
            {
                pieces.Add(compact);
                continue;
            }
            var bezierLimit = (maximumControls - 1) / 3;
            for (var i = 0; i < chunk.Length; i += bezierLimit)
                pieces.Add(FromBezierSpans(chunk.Slice(i, Math.Min(bezierLimit, chunk.Length - i))));
        }
        return pieces.ToArray();
    }

    private static void CheckPeriodic(ReadOnlySpan<Point2d> points, ReadOnlySpan<double> chords)
    {
        if (points.Length < 4 || points[0] != points[^1])
            throw new ArgumentException("A periodic fit requires three distinct samples and exact closure.", nameof(points));
        foreach (var point in points)
            if (!IsPeriodicPoint(point))
                throw new ArgumentException("A periodic fit requires bounded source coordinates.", nameof(points));
        foreach (var chord in chords)
            if (chord <= MinimumChord)
                throw new ArgumentException("Periodic fit chords must exceed the minimum chord width.", nameof(points));
        var second = points[1];
        foreach (var point in points[2..^1])
            if (point != points[0] && point != second)
                return;
        throw new ArgumentException("A periodic fit requires at least three distinct points.", nameof(points));
    }

    private static void SolveNatural(ReadOnlySpan<Point2d> points, ReadOnlySpan<double> chord, Span<Vector2d> moments)
    {
        var diagonal = new double[points.Length - 2];
        var rhs = new Vector3d[diagonal.Length];
        for (var i = 0; i < rhs.Length; i++)
        {
            diagonal[i] = 2 * (chord[i] + chord[i + 1]);
            rhs[i] = ReadRhs(points[i], points[i + 1], points[i + 2], chord[i], chord[i + 1]);
        }
        SolveTridiagonal(diagonal, chord[1..^1], rhs);
        for (var i = 0; i < rhs.Length; i++)
            moments[i + 1] = new(rhs[i].X, rhs[i].Y);
    }

    private static void SolvePeriodic(ReadOnlySpan<Point2d> points, ReadOnlySpan<double> chord, Span<Vector2d> moments)
    {
        var diagonal = new double[chord.Length];
        var rhs = new Vector3d[chord.Length];
        for (var i = 0; i < chord.Length; i++)
        {
            var previous = i == 0 ? chord.Length - 1 : i - 1;
            diagonal[i] = 2 * (chord[previous] + chord[i]);
            rhs[i] = ReadRhs(points[previous], points[i], points[i + 1], chord[previous], chord[i]);
        }

        // Remove the two cyclic corners with a rank-one correction. The third RHS coordinate solves the correction vector.
        var corner = chord[^1];
        var gamma = -diagonal[0];
        diagonal[0] -= gamma;
        diagonal[^1] -= corner * corner / gamma;
        rhs[0] = rhs[0] with { Z = gamma };
        rhs[^1] = rhs[^1] with { Z = corner };
        SolveTridiagonal(diagonal, chord[..^1], rhs);
        var ratio = corner / gamma;
        var denominator = 1 + rhs[0].Z + ratio * rhs[^1].Z;
        if (!(Math.Abs(denominator) > 1e-12 && double.IsFinite(denominator)))
            throw new ArithmeticException("The periodic fit correction is singular.");
        var factor = Divide(new(rhs[0].X + ratio * rhs[^1].X, rhs[0].Y + ratio * rhs[^1].Y), denominator);
        for (var i = 0; i < rhs.Length; i++)
            moments[i] = new Vector2d(rhs[i].X, rhs[i].Y) - factor * rhs[i].Z;
        moments[^1] = moments[0];
    }

    private static Vector3d ReadRhs(Point2d a, Point2d b, Point2d c, double left, double right)
    {
        var difference = (Divide(c.OffsetFrom(b), right) - Divide(b.OffsetFrom(a), left)) * 6;
        return new(difference.X, difference.Y, 0);
    }

    private static void SolveTridiagonal(Span<double> diagonal, ReadOnlySpan<double> offDiagonal, Span<Vector3d> rhs)
    {
        for (var i = 1; i < diagonal.Length; i++)
        {
            var off = offDiagonal[i - 1];
            var factor = off / diagonal[i - 1];
            diagonal[i] -= factor * off;
            rhs[i] = rhs[i].Subtract(rhs[i - 1].Scale(factor));
        }
        for (var i = diagonal.Length - 1; i >= 0; i--)
        {
            if (!(diagonal[i] > 0 && double.IsFinite(diagonal[i])))
                throw new ArithmeticException("The cubic interpolation has an unusable pivot.");
            var next = i < offDiagonal.Length ? rhs[i + 1].Scale(offDiagonal[i]) : default;
            rhs[i] = rhs[i].Subtract(next).Divide(diagonal[i]);
            if (!rhs[i].IsFinite)
                throw new ArithmeticException("The cubic interpolation solve exceeds the finite range.");
        }
    }

    private static BSplineCurve2d? TryCompact(ReadOnlySpan<PlanarFitSpan> spans)
    {
        var knots = new double[spans.Length + 7];
        var widths = new double[spans.Length];
        var t = 0d;
        for (var i = 0; i < spans.Length; i++)
        {
            var next = t + spans[i].ChordWidth;
            if (!(next > t && double.IsFinite(next)))
                return null;
            widths[i] = next - t;
            knots[4 + i] = t = next;
        }
        knots.AsSpan(knots.Length - 4).Fill(t);

        var controls = new Point2d[spans.Length + 3];
        controls[0] = spans[0].Start;
        controls[1] = spans[0].FirstControl;
        for (var i = 0; i < spans.Length - 1; i++)
        {
            var (left, right) = (widths[i], widths[i + 1]);
            var (b, c, ratio) = right >= left
                ? (spans[i + 1].FirstControl, spans[i + 1].SecondControl, left / right)
                : (spans[i].SecondControl, spans[i].FirstControl, right / left);
            controls[i + 2] = b.Along(b.OffsetFrom(c), ratio);
            if (!IsFinite(controls[i + 2]))
                return null;
        }
        controls[^2] = spans[^1].SecondControl;
        controls[^1] = spans[^1].End;

        // Compare the four reconstructed Bézier coefficients of every span before replacing its defining controls.
        var inner = new (Point2d First, Point2d Second)[spans.Length];
        var scale = 1d;
        for (var i = 0; i < spans.Length; i++)
        {
            var before = i == 0 ? 0 : widths[i - 1];
            var after = i + 1 == spans.Length ? 0 : widths[i + 1];
            var total = before + widths[i] + after;
            if (!double.IsFinite(total))
                return null;
            inner[i] = (Lerp(controls[i + 1], controls[i + 2], before / total), Lerp(controls[i + 2], controls[i + 1], after / total));
            var span = spans[i];
            scale = Math.Max(scale, Math.Max(Math.Max(Magnitude(span.Start), Magnitude(span.FirstControl)),
                Math.Max(Magnitude(span.SecondControl), Magnitude(span.End))));
        }
        var tolerance = scale * (Roundoff * 128);
        for (var i = 0; i < spans.Length; i++)
        {
            var (b, c) = inner[i];
            var a = i == 0 ? controls[0] : Lerp(inner[i - 1].Second, b, widths[i - 1] / (widths[i - 1] + widths[i]));
            var d = i + 1 == spans.Length ? controls[^1] : Lerp(c, inner[i + 1].First, widths[i] / (widths[i] + widths[i + 1]));
            var span = spans[i];
            if (!(a.DistanceTo(span.Start) <= tolerance && b.DistanceTo(span.FirstControl) <= tolerance &&
                c.DistanceTo(span.SecondControl) <= tolerance && d.DistanceTo(span.End) <= tolerance))
                return null;
        }
        return new(3, controls, knots);
    }

    private static BSplineCurve2d FromBezierSpans(ReadOnlySpan<PlanarFitSpan> spans)
    {
        var controls = new Point2d[3 * spans.Length + 1];
        var knots = new double[controls.Length + 4];
        controls[0] = spans[0].Start;
        for (var i = 0; i < spans.Length; i++)
        {
            controls[3 * i + 1] = spans[i].FirstControl;
            controls[3 * i + 2] = spans[i].SecondControl;
            controls[3 * i + 3] = spans[i].End;
            knots.AsSpan(4 + 3 * i, i + 1 == spans.Length ? 4 : 3).Fill(i + 1);
        }
        return new(3, controls, knots);
    }

    private static Point2d Lerp(Point2d a, Point2d b, double t) => a.Along(b.OffsetFrom(a), t);
    private static Vector2d Divide(Vector2d vector, double value) => new(vector.X / value, vector.Y / value);
    private static bool IsFinite(Point2d point) => double.IsFinite(point.X) && double.IsFinite(point.Y);
    private static double Magnitude(Point2d point) => Math.Max(Math.Abs(point.X), Math.Abs(point.Y));
    private static bool IsPeriodicPoint(Point2d point) => Magnitude(point) < MaximumPeriodicCoordinate;
}
