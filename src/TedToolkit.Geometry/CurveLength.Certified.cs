// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the certified arc-length bracket in curve/length_bound.rs.

namespace TedToolkit.Geometry;

/// <summary>Represents outward lower and upper bounds on a spatial arc length.</summary>
/// <param name="Lower">The nonnegative lower bound in model units.</param>
/// <param name="Upper">The finite upper bound in model units.</param>
public readonly record struct CurveLengthBounds(double Lower, double Upper);

public static partial class CurveLength
{
    private const int MaximumLengthPieces = 1 << 16;
    private const int MaximumLengthSubdivisionDepth = 32;

    /// <summary>Bounds the arc length of a spatial curve over a finite parameter interval.</summary>
    /// <param name="curve">The spatial curve to measure.</param>
    /// <param name="interval">The closed finite interval in the curve's original chart.</param>
    /// <param name="maximumWidth">The finite nonnegative maximum difference between the bounds, in model units.</param>
    /// <param name="bounds">The outward bounds on success, or the default value on failure.</param>
    /// <param name="cancellationToken">Cancels subdivision of the curve spans.</param>
    /// <returns>True when the length can be enclosed to the requested width.</returns>
    /// <remarks>Each smooth span contributes its arc length. Positional jumps contribute zero length.
    /// A projection pole, an unsupported curve representation, or insufficient precision can prevent a certificate.</remarks>
    /// <exception cref="ArgumentNullException">The curve is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The interval or width is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static bool TryGetLengthBounds(this ICurve3d curve, ParameterInterval interval, double maximumWidth,
        out CurveLengthBounds bounds, CancellationToken cancellationToken = default)
    {
        if (ReadLengthBounds(curve, interval, maximumWidth, out bounds, cancellationToken) == LengthBoundsStatus.WithinWidth)
            return true;
        bounds = default;
        return false;
    }

    /// <summary>Certifies which side of an arc-length limit contains the curve's length over the interval.</summary>
    /// <param name="curve">The spatial curve to measure.</param>
    /// <param name="interval">The closed finite interval in the curve's own parameters.</param>
    /// <param name="limit">The finite nonnegative length limit in model units.</param>
    /// <param name="atMost">True when the length is proved at most the limit, or false when it is proved larger.</param>
    /// <param name="maximumSubdivisions">The maximum number of subdivisions after the initial curve spans are measured.</param>
    /// <param name="cancellationToken">Cancels enclosure and subdivision work.</param>
    /// <returns>True when the length comparison is certified. On failure the output value is false.</returns>
    /// <remarks>Positional jumps between smooth spans contribute zero length. A decision near the
    /// enclosure's rounding floor can remain unresolved even with the full subdivision budget.</remarks>
    /// <exception cref="ArgumentNullException">The curve is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The interval, limit, or subdivision budget is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static bool TryProveLengthAtMost(this ICurve3d curve, ParameterInterval interval, double limit,
        out bool atMost, int maximumSubdivisions = DefaultLimitSubdivisions, CancellationToken cancellationToken = default)
    {
        if (!(limit >= 0 && double.IsFinite(limit)))
            throw new ArgumentOutOfRangeException(nameof(limit));
        ArgumentOutOfRangeException.ThrowIfNegative(maximumSubdivisions);
        var status = ReadLengthBounds(curve, interval, 0, limit, maximumSubdivisions, out _, cancellationToken);
        atMost = status == LengthBoundsStatus.AtMostLimit;
        return atMost || status == LengthBoundsStatus.AboveLimit;
    }

    private const int DefaultLimitSubdivisions = 1024;

    internal static LengthBoundsStatus ReadLengthBounds(ICurve3d curve, ParameterInterval interval, double maximumWidth,
        out CurveLengthBounds bounds, CancellationToken cancellationToken = default) =>
        ReadLengthBounds(curve, interval, maximumWidth, null, MaximumLengthPieces, out bounds, cancellationToken);

    private static LengthBoundsStatus ReadLengthBounds(ICurve3d curve, ParameterInterval interval, double maximumWidth,
        double? limit, int maximumSubdivisions, out CurveLengthBounds bounds, CancellationToken cancellationToken)
    {
        ArgumentNullException.ThrowIfNull(curve);
        if (!(curve.DomainStart <= interval.Min && interval.Min <= interval.Max && interval.Max <= curve.DomainEnd &&
            double.IsFinite(interval.Min) && double.IsFinite(interval.Max) && double.IsFinite(interval.Length)))
            throw new ArgumentOutOfRangeException(nameof(interval));
        if (!(maximumWidth >= 0 && double.IsFinite(maximumWidth)))
            throw new ArgumentOutOfRangeException(nameof(maximumWidth));
        cancellationToken.ThrowIfCancellationRequested();
        bounds = default;
        if (interval.Length == 0)
            return limit.HasValue ? LengthBoundsStatus.AtMostLimit : LengthBoundsStatus.WithinWidth;

        List<RoundedSplineControl[]> nets;
        try
        {
            if (!CertifiedCurveSegments.TryRead(curve, interval, reversed: false, subdivisionDepth: 0, out nets))
                return LengthBoundsStatus.Unavailable;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return LengthBoundsStatus.Unavailable;
        }

        var lower = (RoundedInterval)0;
        var upper = (RoundedInterval)0;
        var pending = new PriorityQueue<LengthPiece, double>();
        foreach (var net in nets)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!limit.HasValue && net.Length is > 2 and <= 17 && !PrepareLengthSpan(net))
                return LengthBoundsStatus.Unavailable;
            if (ReadBezierLengthBounds(net, !limit.HasValue, out var geometric) is not { } measured)
                return LengthBoundsStatus.Unavailable;
            lower += measured.Lower;
            upper += measured.Upper;
            Enqueue(net, measured, 0, geometric);
        }

        var min = 0d;
        var max = double.PositiveInfinity;
        var splitCount = 0;
        var splitBudget = Math.Min(maximumSubdivisions, MaximumLengthPieces - nets.Count);
        while (true)
        {
            min = Math.Max(min, lower.Low);
            max = Math.Min(max, upper.High);
            if (!double.IsFinite(max) || min > max)
                return LengthBoundsStatus.Unavailable;
            if (limit is { } threshold)
            {
                if (max <= threshold)
                    return LengthBoundsStatus.AtMostLimit;
                if (min > threshold)
                    return LengthBoundsStatus.AboveLimit;
            }
            else if (((RoundedInterval)max - min).High <= maximumWidth)
            {
                bounds = new(min, max);
                return LengthBoundsStatus.WithinWidth;
            }
            cancellationToken.ThrowIfCancellationRequested();
            // curve/length_bound.rs::spline_bound orders the queue by the part
            // subdivision can reduce. Stop when even this piece is mostly rounding.
            if (splitCount >= splitBudget || !pending.TryDequeue(out var piece, out var priority) ||
                (!limit.HasValue && -priority <= piece.Bounds.Upper - piece.Bounds.Lower + priority))
            {
                bounds = new(min, max);
                return LengthBoundsStatus.WiderThanRequested;
            }
            var (left, right) = SplineControlNet.SplitBezier<RoundedSplineControl, double>(piece.Controls, .5,
                static (first, second, _) => new(Halfway(first.X, second.X), Halfway(first.Y, second.Y),
                    Halfway(first.Z, second.Z), Halfway(first.Weight, second.Weight)));
            if (ReadBezierLengthBounds(left, !limit.HasValue, out var leftWidth) is not { } a ||
                ReadBezierLengthBounds(right, !limit.HasValue, out var rightWidth) is not { } b)
                return LengthBoundsStatus.Unavailable;
            lower += (RoundedInterval)a.Lower + b.Lower - piece.Bounds.Lower;
            upper += (RoundedInterval)a.Upper + b.Upper - piece.Bounds.Upper;
            Enqueue(left, a, piece.Depth + 1, leftWidth);
            Enqueue(right, b, piece.Depth + 1, rightWidth);
            splitCount++;
        }

        void Enqueue(RoundedSplineControl[] controls, CurveLengthBounds measured, int depth, double geometric)
        {
            if (controls.Length > 2 && depth < MaximumLengthSubdivisionDepth && measured.Upper > measured.Lower)
                pending.Enqueue(new(controls, measured, depth), -geometric);
        }
    }

    private static RoundedInterval Halfway(RoundedInterval first, RoundedInterval second)
    {
        if (first == second)
            return first;
        // A binary average uses one rounding at normal scales. Bound the extra rounding at a subnormal result.
        return RoundedInterval.Outward(Average(first.Low, second.Low), Average(first.High, second.High));

        static double Average(double a, double b)
        {
            var sum = a + b;
            return double.IsFinite(sum) ? sum * .5 : a * .5 + b * .5;
        }
    }

    private static CurveLengthBounds? ReadBezierLengthBounds(ReadOnlySpan<RoundedSplineControl> controls,
        bool narrow, out double geometric)
    {
        geometric = default;
        var first = controls[0].Project();
        var previous = first;
        var polygon = (RoundedInterval)0;
        // With positive weights, each tail sum of normalized Bernstein weights rises from zero to one.
        // Expressing the curve in successive control differences times these tail sums bounds its length by the polygon.
        foreach (var control in controls[1..])
        {
            var point = control.Project();
            polygon += (point - previous).Length().High;
            previous = point;
        }
        var chord = (previous - first).Length().Low;
        if (!first.IsFinite || !double.IsFinite(chord) || !double.IsFinite(polygon.High))
            return null;
        var lower = Math.Max(0, chord);
        var upper = polygon.High;
        geometric = upper - lower;
        // Only width requests consume Simpson certificates. Keep the work-limited
        // threshold decision on its geometric enclosure, as in curve/length_bound.rs.
        if (narrow && controls.Length > 2 && ReadSimpsonBracket(controls) is { } proof)
        {
            var bracket = proof.Length;
            if (bracket.High - bracket.Low < geometric)
                geometric = proof.RemainderWidth;
            lower = Math.Max(lower, bracket.Low);
            upper = Math.Min(upper, bracket.High);
            if (lower > upper)
                return null;
        }
        geometric = Math.Min(geometric, upper - lower);
        return new(lower, upper);
    }

    private readonly record struct LengthPiece(RoundedSplineControl[] Controls, CurveLengthBounds Bounds, int Depth);

    internal enum LengthBoundsStatus
    {
        WithinWidth,
        WiderThanRequested,
        AtMostLimit,
        AboveLimit,
        Unavailable,
    }
}
