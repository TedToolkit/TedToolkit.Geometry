// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore/src/geom/rim_coincidence.rs.

using System.Numerics;
using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

/// <summary>One fitted rational rim curve and the fraction interval it covers on the complete rim.</summary>
/// <param name="Stations">The nonempty subinterval of the complete unit interval.</param>
/// <param name="Curve">A positive-weight clamped spline on [0,1] packed as consecutive Bézier spans.</param>
public readonly record struct RationalRimPiece(ParameterInterval Stations, HomogeneousBSplineCurve Curve);

/// <summary>Encloses the continuous distance between rational rims under a supplied parameter pairing.</summary>
public static class RationalRimQueries
{
    private const int MaximumPieces = 512;
    private const int MaximumDegree = 16;
    private const int MaximumDepth = 12;
    private static Interval Whole => new(double.NegativeInfinity, double.PositiveInfinity);

    /// <summary>Certifies an upper bound on the paired distance between two fitted rims over their complete unit intervals.</summary>
    /// <param name="first">The pieces covering the first rim without gaps or overlaps.</param>
    /// <param name="second">The pieces covering the second rim without gaps or overlaps.</param>
    /// <param name="tolerance">The finite distance tolerance in (0,1].</param>
    /// <param name="remainingWork">The shared work budget. Completed debits are retained if the proof stops.</param>
    /// <param name="reverseFirst">Whether to pair the first rim in reverse.</param>
    /// <param name="reverseSecond">Whether to pair the second rim in reverse.</param>
    /// <returns>A certified upper bound no greater than the tolerance, or null when the proof cannot establish one.</returns>
    /// <exception cref="ArgumentException">The tolerance, rim coverage, curve data, or interval arithmetic is invalid.</exception>
    /// <exception cref="InvalidOperationException">The span or work budget is exhausted.</exception>
    public static double? GetGapBound(ReadOnlySpan<RationalRimPiece> first, ReadOnlySpan<RationalRimPiece> second,
        double tolerance, ref int remainingWork, bool reverseFirst = false, bool reverseSecond = false)
    {
        CheckTolerance(tolerance);
        var a = ReadFittedSpans(first, reverseFirst, ref remainingWork);
        var b = ReadFittedSpans(second, reverseSecond, ref remainingWork);
        return Prove(a, b, tolerance, ref remainingWork);
    }

    /// <summary>Certifies an upper bound from a fitted rim to an original clamped unit-domain spline, including knot insertion rounding.</summary>
    /// <param name="fitted">The pieces covering the fitted rim without gaps or overlaps.</param>
    /// <param name="spline">The original positive-weight spline on [0,1], with no discontinuous breaks.</param>
    /// <param name="tolerance">The finite distance tolerance in (0,1].</param>
    /// <param name="remainingWork">The shared work budget. Completed debits are retained if the proof stops.</param>
    /// <param name="reverseFitted">Whether to pair the fitted rim in reverse.</param>
    /// <param name="reverseSpline">Whether to pair the original spline in reverse.</param>
    /// <returns>A certified upper bound no greater than the tolerance, or null when the proof cannot establish one.</returns>
    /// <exception cref="ArgumentException">The tolerance, rim coverage, curve data, or interval arithmetic is invalid.</exception>
    /// <exception cref="InvalidOperationException">The span or work budget is exhausted.</exception>
    public static double? GetGapBoundToSpline(ReadOnlySpan<RationalRimPiece> fitted, HomogeneousBSplineCurve spline,
        double tolerance, ref int remainingWork, bool reverseFitted = false, bool reverseSpline = false)
    {
        CheckTolerance(tolerance);
        var a = ReadFittedSpans(fitted, reverseFitted, ref remainingWork);
        var b = ReadSplineSpans(spline, reverseSpline, ref remainingWork);
        return Prove(a, b, tolerance, ref remainingWork);
    }

    private static List<RimSpan> ReadFittedSpans(ReadOnlySpan<RationalRimPiece> pieces, bool reverse, ref int work)
    {
        if (pieces.IsEmpty || pieces.Length > MaximumPieces)
            throw Invalid("A rim must contain between one and 512 pieces.");
        Charge(ref work, pieces.Length * (1 + BitOperations.Log2((uint)pieces.Length)));
        var ordered = pieces.ToArray().OrderBy(static piece => piece.Stations.Min);
        var result = new List<RimSpan>();
        var previous = 0d;
        foreach (var piece in ordered)
        {
            var (a, b) = (piece.Stations.Min, piece.Stations.Max);
            if (a != previous || !(a < b && b <= 1) || piece.Curve is not { } curve)
                throw Invalid("Fitted rim pieces must cover the unit interval without gaps or overlaps.");
            var degree = curve.Degree;
            var count = curve.ControlPoints.Length;
            if (degree is < 1 or > MaximumDegree || count <= degree || count > MaximumPieces * degree + 1 ||
                (count - 1) % degree != 0)
                throw Invalid("Fitted rim controls must be packed as consecutive Bézier spans.");
            previous = b;
            Charge(ref work, count + curve.Knots.Length);
            CheckCurveData(curve);
            var spanCount = (count - 1) / degree;
            if (result.Count + spanCount > MaximumPieces)
                throw new InvalidOperationException("The fitted rim exceeds the span budget.");
            var scale = Subtract(b, a);
            var start = 0d;
            for (var i = 0; i < spanCount; i++)
            {
                var endGroup = curve.Knots.Slice((i + 1) * degree + 1, degree);
                var end = endGroup[0];
                if (!(start < end && end <= 1) || endGroup.ContainsAnyExcept(end))
                    throw Invalid("A fitted rim interior knot must occur exactly degree times.");
                var width = Multiply(scale, Subtract(end, start));
                var from = Map(start, a, b, scale);
                var to = Map(end, a, b, scale);
                result.Add(CreateSpan(from, to, width, reverse, degree, i * degree, curve, null));
                start = end;
            }
        }
        if (previous != 1)
            throw Invalid("Fitted rim pieces must cover the entire unit interval.");
        return result;
    }

    private static List<RimSpan> ReadSplineSpans(HomogeneousBSplineCurve curve, bool reverse, ref int work)
    {
        ArgumentNullException.ThrowIfNull(curve);
        var degree = curve.Degree;
        var count = curve.ControlPoints.Length;
        if (degree is < 1 or > MaximumDegree || count <= degree || count > MaximumPieces)
            throw Invalid("The original spline exceeds the allowed degree or control count.");
        Charge(ref work, count + curve.Knots.Length);
        CheckCurveData(curve);
        var interior = curve.Knots[(degree + 1)..count];
        var knots = curve.Knots.ToArray();
        var controls = new RoundedSplineControl[count];
        for (var i = 0; i < controls.Length; i++)
            controls[i] = Exact(curve.ControlPoints[i]);
        List<double> breaks = [0];
        for (var i = 0; i < interior.Length;)
        {
            var knot = interior[i];
            var end = i + 1;
            while (end < interior.Length && interior[end] == knot)
                end++;
            var multiplicity = end - i;
            if (!(knot > 0 && knot < 1) || multiplicity > degree)
                throw Invalid("The original spline must have continuous interior knots.");
            breaks.Add(knot);
            for (var copy = multiplicity; copy < degree; copy++)
            {
                if (controls.Length > MaximumPieces * degree)
                    throw new InvalidOperationException("The original spline exceeds the span budget.");
                InsertKnot(degree, knot, ref knots, ref controls, ref work);
            }
            i = end;
        }
        breaks.Add(1);
        if (controls.Length != (breaks.Count - 1) * degree + 1)
            throw Invalid("The spline cannot be unpacked into consecutive Bézier spans.");
        var result = new List<RimSpan>(breaks.Count - 1);
        for (var i = 0; i < breaks.Count - 1; i++)
        {
            var (start, end) = (breaks[i], breaks[i + 1]);
            var span = CreateSpan(start, end, Subtract(end, start), reverse, degree, i * degree, null, controls);
            Charge(ref work, degree + 1);
            result.Add(span);
        }
        return result;
    }

    private static void CheckCurveData(HomogeneousBSplineCurve curve)
    {
        var degree = curve.Degree;
        var count = curve.ControlPoints.Length;
        if (curve.Knots[..(degree + 1)].ContainsAnyExcept(0d) || curve.Knots[count..].ContainsAnyExcept(1d))
            throw Invalid("The spline must be clamped to the unit interval.");
        foreach (var p in curve.ControlPoints)
            if (!(p.Weight > 0 && double.IsFinite(p.Weight)) || !p.Numerator.IsFinite)
                throw Invalid("Spline controls must be finite with strictly positive weights.");
    }

    private static RimSpan CreateSpan(Interval start, Interval end, Interval width, bool reverse, int degree,
        int offset, HomogeneousBSplineCurve? fitted, RoundedSplineControl[]? spline)
    {
        if (!Finite(width) || width.Low <= 0)
            throw Invalid("The rim span's positive width cannot be certified.");
        if (reverse)
            (start, end) = (Subtract(1, end), Subtract(1, start));
        return new(start, end, width, reverse, degree + 1, offset, fitted, spline);
    }

    private static void InsertKnot(int degree, double knot, ref double[] knots, ref RoundedSplineControl[] controls, ref int work)
    {
        Charge(ref work, 16 * (controls.Length + 1) + knots.Length);
        var span = SplineBasis.FindSpan(knots, degree, knot);
        var next = new RoundedSplineControl[controls.Length + 1];
        controls.AsSpan(0, span - degree + 1).CopyTo(next);
        controls.AsSpan(span).CopyTo(next.AsSpan(span + 1));
        for (var i = span - degree + 1; i <= span; i++)
        {
            var low = knots[i];
            var high = knots[i + degree];
            var alpha = Unit(Divide(Subtract(knot, low), Subtract(high, low)));
            var beta = Unit(Subtract(1, alpha));
            next[i] = Add(Scale(controls[i - 1], beta), Scale(controls[i], alpha));
        }
        var nextKnots = new double[knots.Length + 1];
        knots.AsSpan(0, span + 1).CopyTo(nextKnots);
        nextKnots[span + 1] = knot;
        knots.AsSpan(span + 1).CopyTo(nextKnots.AsSpan(span + 2));
        (knots, controls) = (nextKnots, next);
    }

    private static double? Prove(List<RimSpan> first, List<RimSpan> second, double tolerance, ref int work)
    {
        var upper = 0d;
        var overlap = false;
        foreach (var a in first)
            foreach (var b in second)
            {
                Charge(ref work, 1);
                Interval start = new(Math.Max(a.Start.Low, b.Start.Low), Math.Max(a.Start.High, b.Start.High));
                Interval end = new(Math.Min(a.End.Low, b.End.Low), Math.Min(a.End.High, b.End.High));
                if (end.High < start.Low)
                    continue;
                overlap = true;
                var left = Restrict(a, start, end, ref work);
                var right = Restrict(b, start, end, ref work);
                // The residual is rational Bézier with positive product weights. The projected
                // Bernstein control hull bounds the distance over the entire overlap.
                var product = Difference(left, right, ref work);
                if (Qualify(product, tolerance, 0, ref work) is not { } bound)
                    return null;
                upper = Math.Max(upper, bound);
            }
        if (!overlap)
            throw Invalid("The two rims have no common parameter interval.");
        return upper;
    }

    private static RoundedSplineControl[] Restrict(RimSpan span, Interval start, Interval end, ref int work)
    {
        var a = Unit(Divide(Subtract(start, span.Start), span.Width));
        var b = Unit(Divide(Subtract(end, span.Start), span.Width));
        Charge(ref work, span.Count);
        var points = new RoundedSplineControl[span.Count];
        for (var i = 0; i < points.Length; i++)
        {
            var index = span.Offset + (span.Reverse ? points.Length - 1 - i : i);
            points[i] = span.Fitted is { } curve ? Exact(curve.ControlPoints[index]) : span.Spline![index];
        }
        if (b.Low >= .5)
        {
            var (left, _) = Split(points, b, ref work);
            return Split(left, Unit(Divide(a, b)), ref work).Right;
        }
        if (a.High < 1)
        {
            var (_, right) = Split(points, a, ref work);
            var ratio = Unit(Divide(Subtract(b, a), Subtract(1, a)));
            return Split(right, ratio, ref work).Left;
        }
        throw Invalid("The common span cannot be represented by a finite unit interval.");
    }

    private static (RoundedSplineControl[] Left, RoundedSplineControl[] Right) Split(ReadOnlySpan<RoundedSplineControl> points,
        Interval fraction, ref int work)
    {
        var count = points.Length;
        Charge(ref work, 8 * count * count);
        var left = new RoundedSplineControl[count];
        var right = new RoundedSplineControl[count];
        var row = points.ToArray();
        var complement = Subtract(1, fraction);
        for (var size = count; size > 0; size--)
        {
            left[count - size] = row[0];
            right[size - 1] = row[size - 1];
            for (var i = 0; i + 1 < size; i++)
                row[i] = Add(Scale(row[i], complement), Scale(row[i + 1], fraction));
        }
        return (left, right);
    }

    private static RoundedSplineControl[] Difference(ReadOnlySpan<RoundedSplineControl> first,
        ReadOnlySpan<RoundedSplineControl> second, ref int work)
    {
        var p = first.Length - 1;
        var q = second.Length - 1;
        var count = p + q + 1;
        Charge(ref work, 16 * first.Length * second.Length + 4 * count * count);
        var product = new RoundedSplineControl[count];
        for (var i = 0; i <= p; i++)
            for (var j = 0; j <= q; j++)
            {
                var a = first[i];
                var b = second[j];
                var ratio = Divide(RoundedBernstein.Binomial(p, i) * RoundedBernstein.Binomial(q, j),
                    RoundedBernstein.Binomial(p + q, i + j));
                var coefficient = new RoundedSplineControl(
                    Subtract(Multiply(a.X, b.Weight), Multiply(b.X, a.Weight)),
                    Subtract(Multiply(a.Y, b.Weight), Multiply(b.Y, a.Weight)),
                    Subtract(Multiply(a.Z, b.Weight), Multiply(b.Z, a.Weight)),
                    Multiply(a.Weight, b.Weight));
                product[i + j] = Add(product[i + j], Scale(coefficient, ratio));
            }
        return product;
    }

    private static double? Qualify(RoundedSplineControl[] points, double tolerance, int depth, ref int work)
    {
        Charge(ref work, 16 * points.Length);
        var upper = 0d;
        for (var i = 0; i < points.Length; i++)
        {
            var gap = Distance(points[i]);
            if ((i == 0 || i + 1 == points.Length) && gap.Low > tolerance)
                return null;
            upper = Math.Max(upper, gap.High);
        }
        if (upper <= tolerance)
            return upper;
        if (depth == MaximumDepth)
            return null;
        var (left, right) = Split(points, .5, ref work);
        if (Qualify(left, tolerance, depth + 1, ref work) is not { } a ||
            Qualify(right, tolerance, depth + 1, ref work) is not { } b)
            return null;
        return Math.Max(a, b);
    }

    private static Interval Distance(RoundedSplineControl p)
    {
        var sum = Add(Add(Add(0, Square(Divide(p.X, p.Weight))), Square(Divide(p.Y, p.Weight))), Square(Divide(p.Z, p.Weight)));
        if (!Finite(sum))
            throw Invalid("The rational distance is outside the finite proof range.");
        var result = Round(Math.Sqrt(Math.Max(0, sum.Low)), Math.Sqrt(Math.Max(0, sum.High)));
        if (!Finite(result))
            throw Invalid("The rational distance is outside the finite proof range.");
        return result;
    }

    private static Interval Map(double t, double a, double b, Interval scale) => t switch
    {
        0 => a,
        1 => b,
        _ => Add(a, Multiply(scale, t)),
    };

    private static RoundedSplineControl Exact(HomogeneousPoint3d p) => new(p.Numerator.X, p.Numerator.Y, p.Numerator.Z, p.Weight);

    private static RoundedSplineControl Add(RoundedSplineControl a, RoundedSplineControl b) =>
        new(Add(a.X, b.X), Add(a.Y, b.Y), Add(a.Z, b.Z), Add(a.Weight, b.Weight));

    private static RoundedSplineControl Scale(RoundedSplineControl control, Interval factor) =>
        new(Multiply(control.X, factor), Multiply(control.Y, factor), Multiply(control.Z, factor), Multiply(control.Weight, factor));

    // Rim arithmetic encloses every intermediate operation, including exact zero products.
    // These outward steps retain SolidCore's decisions at tiny bounds and shared stations.
    private static Interval Add(Interval a, Interval b) => Round(a.Low + b.Low, a.High + b.High);

    private static Interval Subtract(Interval a, Interval b) => Finite(a) && a.Low == a.High && a == b
        ? default : Round(a.Low - b.High, a.High - b.Low);

    private static Interval Multiply(Interval a, Interval b)
    {
        var ll = a.Low * b.Low;
        var lh = a.Low * b.High;
        var hl = a.High * b.Low;
        var hh = a.High * b.High;
        return double.IsFinite(ll) && double.IsFinite(lh) && double.IsFinite(hl) && double.IsFinite(hh)
            ? Round(Math.Min(Math.Min(ll, lh), Math.Min(hl, hh)), Math.Max(Math.Max(ll, lh), Math.Max(hl, hh)))
            : Whole;
    }

    private static Interval Divide(Interval a, Interval b) =>
        !Finite(b) || b.Low <= 0 ? Whole : Multiply(a, Round(1 / b.High, 1 / b.Low));

    private static Interval Square(Interval value)
    {
        if (!Finite(value))
            return Whole;
        var low = value.Low <= 0 && value.High >= 0 ? 0 : Math.Min(Math.Abs(value.Low), Math.Abs(value.High));
        var high = value.Magnitude;
        return Round(low * low, high * high);
    }

    private static Interval Round(double low, double high)
    {
        var rounded = Interval.Outward(low, high);
        return Finite(rounded) ? rounded : Whole;
    }

    private static Interval Unit(Interval value)
    {
        Interval clipped = new(Math.Max(0, value.Low), Math.Min(1, value.High));
        if (!Finite(value) || !Finite(clipped))
            throw Invalid("A subdivision fraction could not be enclosed in the unit interval.");
        return clipped;
    }

    private static bool Finite(Interval value) =>
        double.IsFinite(value.Low) && double.IsFinite(value.High) && value.Low <= value.High;

    private static void CheckTolerance(double tolerance)
    {
        if (!(tolerance > 0 && tolerance <= 1))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
    }

    private static void Charge(ref int remaining, int work)
    {
        if (remaining < work)
            throw new InvalidOperationException("The rim proof exceeded its shared work budget.");
        remaining -= work;
    }

    private static ArgumentException Invalid(string message) => new(message);

    private readonly record struct RimSpan(Interval Start, Interval End, Interval Width, bool Reverse, int Count,
        int Offset, HomogeneousBSplineCurve? Fitted, RoundedSplineControl[]? Spline);
}
