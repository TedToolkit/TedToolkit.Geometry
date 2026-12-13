// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts SmBSplineCurve::CreateByJoining and JoinWith in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>A B-spline segment and its orientation in a joined curve.</summary>
/// <param name="Curve">The source curve.</param>
/// <param name="Reversed">Whether the joined curve traverses the source from end to start.</param>
public readonly record struct BSplineJoinSegment(BSplineCurve Curve, bool Reversed = false);

/// <summary>Represents a join refusal when the selected spline endpoints exceed the allowed gap.</summary>
/// <param name="Distance">The distance between the selected endpoint positions in model units.</param>
/// <param name="Tolerance">The maximum gap allowed by the selected endpoint check, in model units.</param>
public readonly record struct BSplineJoinEndsApartRefusal(double Distance, double Tolerance);

public sealed partial class BSplineCurve
{
    private const double JoinRelativeTolerance = .001;

    /// <summary>Joins an ordered chain of spline segments into a single immutable curve.</summary>
    /// <param name="segments">One or more segments in traversal order, with optional reversal of individual curves.</param>
    /// <returns>The joined spline, or null when consecutive endpoints are too far apart.</returns>
    /// <remarks>
    /// The first segment retains its active parameter interval. Subsequent knot vectors are translated
    /// to the preceding end, with join knot multiplicity equal to the maximum input degree.
    /// A gap up to 0.001 times one plus the largest absolute coordinate of the preceding endpoint
    /// is closed by using that endpoint as the shared Cartesian control. The other controls retain
    /// their positions, and weights are scaled to share a junction weight.
    /// </remarks>
    /// <exception cref="ArgumentException">The chain is empty or contains a null curve.</exception>
    /// <exception cref="ArithmeticException">The joined knots or weights exceed the available precision.</exception>
    public static BSplineCurve? Join(ReadOnlySpan<BSplineJoinSegment> segments)
    {
        if (segments.IsEmpty)
            throw new ArgumentException("At least one curve segment is required.", nameof(segments));

        var degree = 0;
        var rational = false;
        foreach (var segment in segments)
        {
            if (segment.Curve is null)
                throw new ArgumentException("Each segment must supply a curve.", nameof(segments));
            degree = Math.Max(degree, segment.Curve.Degree);
            rational |= segment.Curve._weights.Length != 0;
        }

        var first = PrepareJoinSegment(segments[0], degree);
        if (segments.Length == 1)
            return first;

        var points = new List<Point3d>(first._controlPoints);
        var knots = new List<double>(first._knots);
        var weights = new List<double>();
        if (rational)
        {
            if (first._weights.Length == 0)
                weights.AddRange(Enumerable.Repeat(1.0, first._controlPoints.Length));
            else
                weights.AddRange(first._weights);
        }

        for (var i = 1; i < segments.Length; i++)
        {
            var segment = PrepareJoinSegment(segments[i], degree);
            var previousPoint = points[^1];
            var allowedGap = JoinRelativeTolerance * (1 + previousPoint.MaximumMagnitude);
            if (segment._controlPoints[0].OffsetFrom(previousPoint).Length > allowedGap)
                return null;

            var join = knots[^1];
            knots.RemoveAt(knots.Count - 1);
            AppendShiftedKnots(segment, join, knots);
            points.AddRange(segment._controlPoints.AsSpan(1));
            if (rational)
            {
                var precedingWeight = weights[^1];
                if (segment._weights.Length == 0)
                    weights.AddRange(Enumerable.Repeat(precedingWeight, segment._controlPoints.Length - 1));
                else
                    foreach (var weight in segment._weights.AsSpan(1))
                        weights.Add(ScaleJoinWeight(weight, segment._weights[0], precedingWeight));
            }
        }
        if (!double.IsFinite(knots[^1] - knots[0]))
            throw new ArithmeticException("The joined parameter interval exceeds the finite range.");
        return FromControlNet(degree, points.ToArray(), knots.ToArray(), weights.ToArray());
    }

    /// <summary>Joins another spline to a selected endpoint of this curve.</summary>
    /// <param name="other">The curve to append or prepend.</param>
    /// <param name="end">The endpoint of this curve used for the join.</param>
    /// <param name="otherEnd">The endpoint of the other curve used for the join.</param>
    /// <param name="gapTolerance">The optional endpoint gap in model units. The default is 0.001 times the combined sampled lengths.</param>
    /// <returns>The joined curve in this curve's traversal direction, or null when the endpoints fail a gap check.</returns>
    /// <remarks>
    /// A straight, contiguous pair can collapse to a degree-one spline on [0, 1].
    /// Other pairs retain their segment parameter widths and also use the coordinate-scaled gap check of
    /// <see cref="Join"/>. The first segment in the output keeps its interval and the shared Cartesian control.
    /// </remarks>
    /// <exception cref="ArgumentNullException">The other curve is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">An endpoint or the gap tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">The joined knots or weights exceed the available precision.</exception>
    public BSplineCurve? JoinWith(BSplineCurve other, CurveEnd end, CurveEnd otherEnd, double? gapTolerance = null) =>
        JoinWith(other, end, otherEnd, out _, gapTolerance);

    /// <summary>Joins another spline at a selected endpoint and reports an excessive gap between the selected endpoints.</summary>
    /// <param name="other">The curve to append or prepend.</param>
    /// <param name="end">The endpoint of this curve used for the join.</param>
    /// <param name="otherEnd">The endpoint of the other curve used for the join.</param>
    /// <param name="refusal">The measured gap and accepted tolerance when the selected endpoints exceed that tolerance.
    /// This value is <see langword="null"/> on success and when the subsequent chain-joining check refuses the join.</param>
    /// <param name="gapTolerance">The optional endpoint gap in model units. The default is 0.001 times the combined sampled lengths.</param>
    /// <returns>The joined curve in this curve's traversal direction, or <see langword="null"/> when either gap check refuses the join.</returns>
    /// <exception cref="ArgumentNullException">The other curve is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">An endpoint or the gap tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">The joined knots or weights exceed the available precision.</exception>
    public BSplineCurve? JoinWith(BSplineCurve other, CurveEnd end, CurveEnd otherEnd,
        out BSplineJoinEndsApartRefusal? refusal, double? gapTolerance = null)
    {
        refusal = null;
        ArgumentNullException.ThrowIfNull(other);
        ValidateJoinEnd(end, nameof(end));
        ValidateJoinEnd(otherEnd, nameof(otherEnd));
        ValidateJoinTolerance(gapTolerance);

        var start = Evaluate(DomainStart);
        var finish = Evaluate(DomainEnd);
        var otherStart = other.Evaluate(other.DomainStart);
        var otherFinish = other.Evaluate(other.DomainEnd);
        var shared = end == CurveEnd.End ? finish : start;
        var otherShared = otherEnd == CurveEnd.End ? otherFinish : otherStart;
        var tolerance = gapTolerance ?? (GetDefaultJoinTolerance() + other.GetDefaultJoinTolerance());
        var distance = shared.OffsetFrom(otherShared).Length;
        if (distance > tolerance)
        {
            refusal = new(distance, tolerance);
            return null;
        }

        var otherFar = otherEnd == CurveEnd.End ? otherStart : otherFinish;
        var joinedStart = end == CurveEnd.End ? start : otherFar;
        var joinedEnd = end == CurveEnd.End ? otherFar : finish;
        if (tolerance > 0 && IsJoinLine(start, finish, tolerance) && other.IsJoinLine(otherStart, otherFinish, tolerance) &&
            LineSegment3d.CanJoinAlongChord(joinedStart, joinedEnd, shared, otherShared, tolerance))
            return new LineSegment3d(joinedStart, joinedEnd).ToBSplineCurve();

        var current = new BSplineJoinSegment(this);
        return end == CurveEnd.End
            ? Join([current, new(other, otherEnd == CurveEnd.End)])
            : Join([new(other, otherEnd == CurveEnd.Start), current]);
    }

    private static BSplineCurve PrepareJoinSegment(BSplineJoinSegment segment, int degree)
    {
        var curve = segment.Curve.ElevateDegree(degree);
        if (!curve.IsClamped)
            curve = curve.ClampEndpoint(atStart: true).ClampEndpoint(atStart: false);
        return segment.Reversed ? curve.Reverse() : curve;
    }

    private static void AppendShiftedKnots(BSplineCurve segment, double join, List<double> knots)
    {
        var start = segment.DomainStart;
        var previousSource = start;
        foreach (var knot in segment._knots.AsSpan(segment.Degree + 1))
        {
            var translated = knot;
            if (start != join)
            {
                var offset = SplineKnots.AddWithResidual(knot, -start, out var offsetError);
                var value = SplineKnots.AddWithResidual(join, offset, out var valueError);
                translated = value + (offsetError + valueError);
            }
            if (!double.IsFinite(translated) || (knot != previousSource && translated <= knots[^1]))
                throw new ArithmeticException("The join cannot translate all distinct knots in increasing order.");
            knots.Add(translated);
            previousSource = knot;
        }
    }

    private static double ScaleJoinWeight(double weight, double start, double joined)
    {
        if (start == joined)
            return weight;
        if (weight == start)
            return joined;

        // Work with mantissas so an overflowing quotient of endpoint weights can still have a finite product.
        var weightPower = Math.ILogB(weight);
        var startPower = Math.ILogB(start);
        var joinedPower = Math.ILogB(joined);
        var mantissa = Math.ScaleB(weight, -weightPower) / Math.ScaleB(start, -startPower) * Math.ScaleB(joined, -joinedPower);
        var scaled = Math.ScaleB(mantissa, weightPower - startPower + joinedPower);
        if (!(scaled > 0 && double.IsFinite(scaled)))
            throw new ArithmeticException("The weights cannot share the preceding junction's homogeneous scale.");
        return scaled;
    }

    private double GetDefaultJoinTolerance()
    {
        var previous = Evaluate(DomainStart);
        var tolerance = 0.0;
        for (var i = 1; i <= 10; i++)
        {
            var parameter = i == 10 ? DomainEnd : DomainStart + (DomainEnd - DomainStart) * (i / 10.0);
            var point = Evaluate(parameter);
            tolerance += JoinRelativeTolerance * point.OffsetFrom(previous).Length;
            previous = point;
        }
        return tolerance;
    }

    private bool IsJoinLine(Point3d start, Point3d end, double tolerance)
    {
        var chord = end.OffsetFrom(start);
        if (chord.Length < tolerance || !chord.TryNormalizeDirection(out var direction))
            return false;

        if (IsClamped && _weights.Length == 0 && _controlPoints.Length == Degree + 1)
        {
            var step = chord.Divide(Degree);
            var matches = true;
            for (var i = 1; i < _controlPoints.Length && matches; i++)
                matches = _controlPoints[i].OffsetFrom(_controlPoints[i - 1]).Subtract(step).Length <= tolerance;
            if (matches)
                return true;
        }

        var previous = start;
        var sampleStep = chord.Scale(.25);
        var parallelThreshold = Math.Cos(Math.PI / 180);
        for (var i = 1; i <= 4; i++)
        {
            var parameter = i == 4 ? DomainEnd : DomainStart + (DomainEnd - DomainStart) * (i / 4.0);
            var (sample, tangent) = EvaluateWithDerivative(parameter, SplineKnotSide.Left);
            if (sample.OffsetFrom(previous).Subtract(sampleStep).Length > tolerance ||
                !tangent.TryNormalizeDirection(out var unit) || Math.Abs(unit.Dot(direction)) < parallelThreshold)
                return false;
            previous = sample;
        }
        return true;
    }

    internal static void ValidateJoinEnd(CurveEnd end, string argument)
    {
        if (end is not (CurveEnd.Start or CurveEnd.End))
            throw new ArgumentOutOfRangeException(argument);
    }

    internal static void ValidateJoinTolerance(double? gapTolerance)
    {
        if (gapTolerance is { } tolerance && !(tolerance >= 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(gapTolerance));
    }
}
