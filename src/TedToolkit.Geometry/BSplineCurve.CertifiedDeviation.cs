// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the curve certificates in SolidCore's nurbs/crv_deviation.rs.

using System.Runtime.InteropServices;

namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    private const int MaximumDeviationDegree = 17;

    /// <summary>Bounds the distance between two polynomial splines everywhere at corresponding parameters.</summary>
    /// <param name="other">A clamped polynomial spline over the same domain.</param>
    /// <returns>An upper bound in model units, including the rounding of the certificate.</returns>
    /// <remarks>Both degrees must be at most 17. Bézier pieces are compared across the union of both knot partitions.</remarks>
    /// <exception cref="ArgumentNullException">The other curve is null.</exception>
    /// <exception cref="ArgumentException">A curve is rational or unclamped, a degree is unsupported, or the domains differ.</exception>
    /// <exception cref="ArithmeticException">The bound exceeds the finite coordinate range.</exception>
    public double GetCertifiedDeviationBound(BSplineCurve other)
    {
        ArgumentNullException.ThrowIfNull(other);
        RequirePolynomialDeviationCurve();
        other.RequirePolynomialDeviationCurve();
        if (DomainStart != other.DomainStart || DomainEnd != other.DomainEnd)
            throw new ArgumentException("The curves must share a parameter domain.", nameof(other));
        var interval = new ParameterInterval(DomainStart, DomainEnd);
        return GetDeviationBound(other, interval, interval, interval);
    }

    /// <summary>Certifies a bidirectional Hausdorff distance upper bound for two restricted polynomial splines.</summary>
    /// <param name="other">The second clamped polynomial spline.</param>
    /// <param name="interval">The finite interval on this curve.</param>
    /// <param name="otherInterval">The finite interval on the other curve.</param>
    /// <returns>An upper bound in model units, including the rounding of the certificate.</returns>
    /// <remarks>The shared parameter interval compares corresponding Bézier pieces. Outside it, each curve is compared with the opposite interval's endpoint.</remarks>
    /// <exception cref="ArgumentNullException">The other curve is null.</exception>
    /// <exception cref="ArgumentException">A spline is unsupported, an interval is invalid, or the overlap has zero length.</exception>
    /// <exception cref="ArithmeticException">The bound exceeds the finite coordinate range.</exception>
    public double GetCertifiedHausdorffBound(BSplineCurve other, ParameterInterval interval, ParameterInterval otherInterval)
    {
        ArgumentNullException.ThrowIfNull(other);
        RequirePolynomialDeviationCurve();
        other.RequirePolynomialDeviationCurve();
        if (!(DomainStart <= interval.Min && interval.Min <= interval.Max && interval.Max <= DomainEnd))
            throw new ArgumentOutOfRangeException(nameof(interval));
        if (!(other.DomainStart <= otherInterval.Min && otherInterval.Min <= otherInterval.Max && otherInterval.Max <= other.DomainEnd))
            throw new ArgumentOutOfRangeException(nameof(otherInterval));
        var lo = Math.Max(interval.Min, otherInterval.Min);
        var hi = Math.Min(interval.Max, otherInterval.Max);
        if (!(lo < hi))
            throw new ArgumentException("The intervals must share a positive-length parameter range.", nameof(otherInterval));
        return GetDeviationBound(other, interval, otherInterval, new(lo, hi));
    }

    /// <summary>Certifies an upper bound on the distance from each supplied point to the curve at its assigned parameter.</summary>
    /// <param name="parameters">One finite parameter inside the curve's domain per point.</param>
    /// <param name="points">The finite fitted points, paired in the same order as the parameters.</param>
    /// <returns>An upper bound in model units, including the rounding of evaluation.</returns>
    /// <remarks>Polynomial splines of degree at most 17 are supported, including unclamped curves.</remarks>
    /// <exception cref="ArgumentException">The spline is unsupported, the counts differ, a point is not finite, or a parameter is outside the domain.</exception>
    /// <exception cref="ArithmeticException">The bound exceeds the finite coordinate range.</exception>
    public double GetCertifiedInterpolationBound(ReadOnlySpan<double> parameters, ReadOnlySpan<Point3d> points)
    {
        if (!Weights.IsEmpty || Degree > MaximumDeviationDegree)
            throw new ArgumentException("A polynomial spline of degree at most 17 is required.");
        if (parameters.Length != points.Length)
            throw new ArgumentException("Provide one parameter for each point.", nameof(parameters));

        var size = 0d;
        foreach (var control in _controlPoints)
            size = Math.Max(size, control.MaximumMagnitude);
        var largest = 0d;
        for (var i = 0; i < parameters.Length; i++)
        {
            if (!points[i].IsFinite)
                throw new ArgumentException("The fitted points must be finite.", nameof(points));
            var position = Evaluate(parameters[i]);
            largest = Math.Max(largest, ReadDeviationDistance(position.OffsetFrom(points[i])));
        }

        var operations = 12 * Degree + 4;
        var error = 2 * DeviationGamma(operations) * size;
        if (size > 0)
            error += 2d * operations * double.Epsilon;
        return RoundDeviationBound((largest + error) * (1 + DeviationGamma(2)));
    }

    private double GetDeviationBound(BSplineCurve other, ParameterInterval interval, ParameterInterval otherInterval, ParameterInterval overlap,
        ReadOnlySpan<double> fitBreaks = default, Span<double> deviations = default, CancellationToken cancellationToken = default)
    {
        var cutSet = new SortedSet<double>(_knots) { interval.Min, interval.Max, otherInterval.Min, otherInterval.Max };
        cutSet.UnionWith(other._knots);
        var cuts = cutSet.ToArray();
        var origin = _controlPoints[0];
        var first = MoveForDeviation(origin, out var firstSize);
        var second = other.MoveForDeviation(origin, out var secondSize);
        var size = Math.Max(firstSize, secondSize);
        if (size == 0)
            return 0;

        var a = first.RefineForCertificate(cuts, out var countA);
        var b = second.RefineForCertificate(cuts, out var countB);
        var targetDegree = Math.Max(Degree, other.Degree);
        var largest = 0d;
        var ai = Degree;
        var bi = other.Degree;
        var firstCut = Array.BinarySearch(cuts, overlap.Min);
        var lastCut = Array.BinarySearch(cuts, overlap.Max);
        var commonStartA = default(Point3d);
        var commonStartB = default(Point3d);
        var fitSpan = 0;
        for (var i = firstCut; i < lastCut; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            while (a._knots[ai + 1] <= cuts[i])
                ai++;
            while (b._knots[bi + 1] <= cuts[i])
                bi++;
            var left = a._controlPoints.AsSpan(ai - Degree, Degree + 1);
            var right = b._controlPoints.AsSpan(bi - other.Degree, other.Degree + 1);
            if (i == firstCut)
                (commonStartA, commonStartB) = (left[0], right[0]);
            var pieceGap = 0d;
            for (var row = 0; row <= targetDegree; row++)
            {
                var x = ReadElevatedDeviationControl(left, targetDegree, row);
                var y = ReadElevatedDeviationControl(right, targetDegree, row);
                pieceGap = Math.Max(pieceGap, ReadDeviationDistance(x.Subtract(y)));
            }
            largest = Math.Max(largest, pieceGap);
            if (deviations.IsEmpty)
                continue;
            while (cuts[i] >= fitBreaks[fitSpan + 1])
                fitSpan++;
            deviations[fitSpan] = Math.Max(deviations[fitSpan], pieceGap);
        }

        var moved = DeviationGamma(2) * size;
        var errorA = ReadDeviationRoundoff(countA, Degree, targetDegree, size) + moved;
        var errorB = ReadDeviationRoundoff(countB, other.Degree, targetDegree, size) + moved;
        // Account for absolute error when products enter the subnormal range.
        var underflow = (24d * ((long)countA + countB + 2) + 32d * targetDegree + 16) * double.Epsilon;
        var error = 2 * (errorA + errorB) + underflow;
        var rounding = 1 + DeviationGamma(2);
        for (var i = 0; i < deviations.Length; i++)
            deviations[i] = RoundDeviationBound((deviations[i] + error) * rounding);
        if (interval.Min == otherInterval.Min && interval.Max == otherInterval.Max)
            return RoundDeviationBound((largest + error) * rounding);

        var tailA = a.ReadDeviationOutsideOverlap(interval, overlap, commonStartA, a._controlPoints[ai]);
        var tailB = b.ReadDeviationOutsideOverlap(otherInterval, overlap, commonStartB, b._controlPoints[bi]);
        return RoundDeviationBound((largest + Math.Max(tailA, tailB) + error + 4 * Math.Max(errorA, errorB) + underflow) *
            (1 + DeviationGamma(5)));
    }

    private double ReadDeviationOutsideOverlap(ParameterInterval interval, ParameterInterval overlap, Point3d start, Point3d end)
    {
        if (interval.Min == overlap.Min && interval.Max == overlap.Max)
            return 0;
        var largest = 0d;
        for (var span = Degree; span < _controlPoints.Length; span++)
        {
            var lo = _knots[span];
            var hi = _knots[span + 1];
            if (lo == hi || lo < interval.Min || hi > interval.Max || (lo < overlap.Max && hi > overlap.Min))
                continue;
            var anchor = hi <= overlap.Min ? start : end;
            foreach (var control in _controlPoints.AsSpan(span - Degree, Degree + 1))
                largest = Math.Max(largest, ReadDeviationDistance(control.OffsetFrom(anchor)));
        }
        return largest;
    }

    private void RequirePolynomialDeviationCurve()
    {
        if (!Weights.IsEmpty || !IsClamped || Degree > MaximumDeviationDegree)
            throw new ArgumentException("A clamped polynomial spline of degree at most 17 is required.");
    }

    private BSplineCurve MoveForDeviation(Point3d origin, out double size)
    {
        size = 0;
        var points = new Point3d[_controlPoints.Length];
        for (var i = 0; i < points.Length; i++)
        {
            var local = _controlPoints[i].OffsetFrom(origin);
            if (!local.IsFinite)
                throw new ArithmeticException("The local curve coordinates exceed the finite range.");
            size = Math.Max(size, local.MaximumMagnitude);
            points[i] = local.AsPoint();
        }
        return FromControlNet(Degree, points, _knots);
    }

    private BSplineCurve RefineForCertificate(ReadOnlySpan<double> cuts, out int count)
    {
        var pending = new List<double>();
        var index = Degree + 1;
        foreach (var knot in cuts)
        {
            if (knot <= DomainStart)
                continue;
            if (knot >= DomainEnd)
                break;
            var start = index;
            while (index < _controlPoints.Length && _knots[index] == knot)
                index++;
            for (var copy = index - start; copy < Degree; copy++)
                pending.Add(knot);
        }
        count = pending.Count;
        return count == 0 ? this : InsertSortedKnots(CollectionsMarshal.AsSpan(pending), nameof(cuts));
    }

    private static Vector3d ReadElevatedDeviationControl(ReadOnlySpan<Point3d> controls, int targetDegree, int row)
    {
        var degree = controls.Length - 1;
        var increment = targetDegree - degree;
        if (increment == 0)
            return controls[row].OffsetFrom(default);

        var denominator = RoundedBernstein.Binomial(targetDegree, row);
        var point = default(Vector3d);
        for (var j = Math.Max(0, row - increment); j <= Math.Min(degree, row); j++)
        {
            var numerator = RoundedBernstein.Binomial(degree, j) * RoundedBernstein.Binomial(increment, row - j);
            point = point.Add(controls[j].OffsetFrom(default).Scale((double)numerator / denominator));
        }
        return point;
    }

    private static double ReadDeviationRoundoff(int insertionCount, int degree, int targetDegree, double size)
    {
        var error = 2 * DeviationGamma(12 * (insertionCount + 1d)) * size;
        return degree == targetDegree ? error : error + DeviationGamma(8 * targetDegree) * (size + error);
    }

    private static double ReadDeviationDistance(Vector3d difference)
    {
        var length = difference.Length;
        return length == 0 ? 0 : length * (1 + DeviationGamma(8)) + 4 * double.Epsilon;
    }

    private static double RoundDeviationBound(double bound)
    {
        var rounded = bound == 0 ? 0 : Math.BitIncrement(bound);
        if (!double.IsFinite(rounded))
            throw new ArithmeticException("The curve deviation bound exceeds the finite range.");
        return rounded;
    }

    private static double DeviationGamma(double operations)
    {
        var unit = operations * 1.1102230246251565e-16;
        return unit / (1 - unit);
    }
}
